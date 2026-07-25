/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for FreeRTOS applications
  ******************************************************************************
  */
/* USER CODE END Header */

#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "app_servo.h"
#include "app_motor.h"
#include "app_vision.h"
#include "app_kinematics.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum
{
  ARM_STATE_TRACK_SEARCH = 0,
  ARM_STATE_TRACK_SEARCH_WAIT,
  ARM_STATE_ARM_SEARCH,
  ARM_STATE_ARM_SEARCH_WAIT,
  ARM_STATE_CONFIRM,
  ARM_STATE_PREPARE,
  ARM_STATE_APPROACH,
  ARM_STATE_DESCEND,
  ARM_STATE_PUSH,
  ARM_STATE_GRIP,
  ARM_STATE_LIFT,
  ARM_STATE_HOLD
} ArmState;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define SEARCH_POSE_MOVE_TIME_MS 1800U
#define ARM_WIRING_TEST 0U
#define TRACK_TEST_SPEED 250U
#define VISION_FRESH_TIMEOUT_MS 500U
#define VISION_CONFIRM_FRAMES 5U
#define VISION_FRAME_CENTER_X_PX 160
#define VISION_FRAME_CENTER_Y_PX 120
#define VISION_FRAME_MARGIN_PX 20
#define VISION_FRAME_MAX_X_PX 320
#define VISION_FRAME_MAX_Y_PX 240
#define VISION_GRAB_DX_MIN_PX -35
#define VISION_GRAB_DX_MAX_PX 35
#define VISION_TRACK_CENTER_TOL_PX 35
#define TRACK_READY_CONFIRM_FRAMES 5U
#define VISION_ARM_ALIGN_TRIGGER_MARGIN_PX 10
#define VISION_MAX_ABS_DY_PX 90
#define ARM_SEARCH_LOST_SWEEP_FRAMES 6U
#define TRACK_SEARCH_TURN_SPEED 180
#define TRACK_ALIGN_TURN_SPEED 170
#define TRACK_ALIGN_TURN_TIME_MS 120U
#define TRACK_FORWARD_SPEED 150
#define TRACK_BACKWARD_SPEED 170
#define TRACK_MOVE_TIME_MS 150U
#define TRACK_LOST_HOLD_FRAMES 4U
#define TRACK_NUDGE_SPEED 190
#define TRACK_NUDGE_TIME_MS 220U
#define TRACK_ALIGN_TRIGGER_MARGIN_PX 10
#define TRACK_ALIGN_STABLE_FRAMES 1U
#define TRACK_TARGET_DIST_MM 300U
#define TRACK_TARGET_DIST_TOL_MM 60U
#define GRAB_MIN_CONF 45U
#define GRAB_MIN_DIST_MM 120U
#define GRAB_MAX_DIST_MM 650U
#define CAMERA_TO_GRIPPER_X_MM -55
#define CAMERA_TO_GRIPPER_Y_MM 50
#define CAMERA_X_MM_PER_PIXEL_NUM 3
#define CAMERA_X_MM_PER_PIXEL_DEN 2
#define TARGET_GRAB_X_BIAS_MM 50
#define TARGET_PUSH_Y_OFFSET_MM 130
#define TARGET_MIN_Y_MM 120
#define TARGET_MAX_Y_MM 280
#define TARGET_SEARCH_Z_MM 0
#define TARGET_GRAB_Z_MM -185
#define TARGET_LIFT_Z_MM 0
#define TARGET_GRIP_ANGLE_DEG -72
#define GRAB_WRIST_DROP_US 220
#define GRIPPER_OPEN_US APP_SERVO_MIN_US
#define GRIPPER_CLOSE_US 1850U
#define CAMERA_SERVO_HOLD_US 1500U

#define SEARCH_DJ0_BASE_US     1500U
#define SEARCH_DJ1_SHOULDER_US 1380U
#define SEARCH_DJ2_ELBOW_US    2420U
#define SEARCH_DJ3_WRIST_US    1200U
#define SEARCH_DJ4_CAMERA_US   1500U
#define SEARCH_DJ5_GRIPPER_US  APP_SERVO_MIN_US

#define ARM_SEARCH_DJ0_BASE_US     1500U
#define ARM_SEARCH_DJ1_SHOULDER_US 980U
#define ARM_SEARCH_DJ2_ELBOW_US    1920U
#define ARM_SEARCH_DJ3_WRIST_US    1350U
#define ARM_SEARCH_DJ4_CAMERA_US   1500U
#define ARM_SEARCH_DJ5_GRIPPER_US  APP_SERVO_MIN_US

#define CALIBRATION_DJ0_BASE_US     1500U
#define CALIBRATION_DJ1_SHOULDER_US 1200U
#define CALIBRATION_DJ2_ELBOW_US    1500U
#define CALIBRATION_DJ3_WRIST_US    1500U
#define CALIBRATION_DJ4_CAMERA_US   1500U
#define CALIBRATION_DJ5_GRIPPER_US  APP_SERVO_MIN_US

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
static uint16_t SearchPosePulseUs[APP_SERVO_COUNT] =
{
  SEARCH_DJ0_BASE_US,
  SEARCH_DJ1_SHOULDER_US,
  SEARCH_DJ2_ELBOW_US,
  SEARCH_DJ3_WRIST_US,
  SEARCH_DJ4_CAMERA_US,
  SEARCH_DJ5_GRIPPER_US
};

static uint16_t ArmSearchPosePulseUs[APP_SERVO_COUNT] =
{
  ARM_SEARCH_DJ0_BASE_US,
  ARM_SEARCH_DJ1_SHOULDER_US,
  ARM_SEARCH_DJ2_ELBOW_US,
  ARM_SEARCH_DJ3_WRIST_US,
  ARM_SEARCH_DJ4_CAMERA_US,
  ARM_SEARCH_DJ5_GRIPPER_US
};

static const uint16_t CalibrationPosePulseUs[APP_SERVO_COUNT] =
{
  CALIBRATION_DJ0_BASE_US,
  CALIBRATION_DJ1_SHOULDER_US,
  CALIBRATION_DJ2_ELBOW_US,
  CALIBRATION_DJ3_WRIST_US,
  CALIBRATION_DJ4_CAMERA_US,
  CALIBRATION_DJ5_GRIPPER_US
};

static volatile ArmState ArmStateCurrent = ARM_STATE_TRACK_SEARCH;

/* USER CODE END Variables */

/* Definitions for armTask */
osThreadId_t armTaskHandle;
const osThreadAttr_t armTask_attributes = {
  .name = "armTask",
  .stack_size = 320 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};

/* Definitions for trackTask */
osThreadId_t trackTaskHandle;
const osThreadAttr_t trackTask_attributes = {
  .name = "trackTask",
  .stack_size = 160 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Definitions for ledTask */
osThreadId_t ledTaskHandle;
const osThreadAttr_t ledTask_attributes = {
  .name = "ledTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow,
};

/* Definitions for visionTask */
osThreadId_t visionTaskHandle;
const osThreadAttr_t visionTask_attributes = {
  .name = "visionTask",
  .stack_size = 192 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static void ArmSetSearchPose(uint16_t time_ms);
static void ArmSetArmSearchPose(uint16_t time_ms);
static void ArmSetPose(const uint16_t pulse_us[APP_SERVO_COUNT], uint16_t time_ms);
static void ArmSetKinematicsPose(const AppKinematicsPose *pose, uint16_t gripper_us, uint16_t time_ms);
static uint8_t ArmBuildTarget(const VisionTarget *vision, int16_t z_mm, int16_t x_bias_mm, AppKinematicsTarget *target);
static uint8_t VisionTargetUsable(const VisionTarget *target);
static uint8_t VisionTargetReady(const VisionTarget *target);
static uint8_t VisionTargetTrackReady(const VisionTarget *target);
static uint8_t VisionTargetDetected(const VisionTarget *target);
static uint8_t VisionTargetNeedsEdgeNudge(const VisionTarget *target);
static void ArmNudgeTargetIntoFrame(const VisionTarget *target);
/* USER CODE END FunctionPrototypes */

void StartArmTask(void *argument);
void StartTrackTask(void *argument);
void StartLedTask(void *argument);
void StartVisionTask(void *argument);

void MX_FREERTOS_Init(void);

void MX_FREERTOS_Init(void)
{
  /* USER CODE BEGIN Init */
  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* USER CODE END RTOS_QUEUES */

  armTaskHandle = osThreadNew(StartArmTask, NULL, &armTask_attributes);
  visionTaskHandle = osThreadNew(StartVisionTask, NULL, &visionTask_attributes);
  trackTaskHandle = osThreadNew(StartTrackTask, NULL, &trackTask_attributes);
  ledTaskHandle = osThreadNew(StartLedTask, NULL, &ledTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* USER CODE END RTOS_EVENTS */
}

static void ArmSetSearchPose(uint16_t time_ms)
{
  ArmSetPose(SearchPosePulseUs, time_ms);
}

static void ArmSetArmSearchPose(uint16_t time_ms)
{
  ArmSetPose(ArmSearchPosePulseUs, time_ms);
}

static void ArmSetPose(const uint16_t pulse_us[APP_SERVO_COUNT], uint16_t time_ms)
{
  uint8_t i;

  for (i = 0; i < APP_SERVO_COUNT; i++)
  {
    AppServo_SetPulseTime(i, pulse_us[i], time_ms);
  }
}

static void ArmSetKinematicsPose(const AppKinematicsPose *pose, uint16_t gripper_us, uint16_t time_ms)
{
  uint8_t i;
  uint16_t wrist_pulse_us;

  if (pose == NULL)
  {
    return;
  }

  for (i = 0; i < 4U; i++)
  {
    AppServo_SetPulseTime(i, pose->pulse[i], time_ms);
  }
  wrist_pulse_us = pose->pulse[3];
  if (wrist_pulse_us > (APP_SERVO_MIN_US + GRAB_WRIST_DROP_US))
  {
    wrist_pulse_us = (uint16_t)(wrist_pulse_us - GRAB_WRIST_DROP_US);
  }
  else
  {
    wrist_pulse_us = APP_SERVO_MIN_US;
  }
  AppServo_SetPulseTime(3U, wrist_pulse_us, time_ms);
  AppServo_SetPulseTime(4U, CAMERA_SERVO_HOLD_US, time_ms);
  AppServo_SetPulseTime(5U, gripper_us, time_ms);
}

static uint8_t ArmBuildTarget(const VisionTarget *vision, int16_t z_mm, int16_t x_bias_mm, AppKinematicsTarget *target)
{
  int32_t x_mm;
  int32_t y_mm;

  if ((vision == NULL) || (target == NULL) || (vision->found == 0U))
  {
    return 0U;
  }

  x_mm = (((int32_t)vision->dx * CAMERA_X_MM_PER_PIXEL_NUM) / CAMERA_X_MM_PER_PIXEL_DEN) +
         CAMERA_TO_GRIPPER_X_MM + (int32_t)x_bias_mm;
  y_mm = (int32_t)vision->dist_mm - CAMERA_TO_GRIPPER_Y_MM;

  if (y_mm < TARGET_MIN_Y_MM)
  {
    y_mm = TARGET_MIN_Y_MM;
  }
  if (y_mm > TARGET_MAX_Y_MM)
  {
    y_mm = TARGET_MAX_Y_MM;
  }
  target->x_mm = (int16_t)x_mm;
  target->y_mm = (int16_t)y_mm;
  target->z_mm = z_mm;
  target->grip_angle_deg = TARGET_GRIP_ANGLE_DEG;

  return 1U;
}

static uint8_t VisionTargetReady(const VisionTarget *target)
{
  int16_t left_px;
  int16_t right_px;
  int16_t top_px;
  int16_t bottom_px;

  if (target == NULL)
  {
    return 0U;
  }

  if ((target->found == 0U) || (AppVision_IsFresh(VISION_FRESH_TIMEOUT_MS) == 0U))
  {
    return 0U;
  }

  if ((target->conf < GRAB_MIN_CONF) ||
      (target->dist_mm < GRAB_MIN_DIST_MM) ||
      (target->dist_mm > GRAB_MAX_DIST_MM))
  {
    return 0U;
  }

  if ((target->dx < VISION_GRAB_DX_MIN_PX) ||
      (target->dx > VISION_GRAB_DX_MAX_PX))
  {
    return 0U;
  }

  if ((target->dy < -VISION_MAX_ABS_DY_PX) ||
      (target->dy > VISION_MAX_ABS_DY_PX))
  {
    return 0U;
  }

  left_px = (int16_t)(VISION_FRAME_CENTER_X_PX + target->dx - ((int16_t)target->w / 2));
  right_px = (int16_t)(VISION_FRAME_CENTER_X_PX + target->dx + ((int16_t)target->w / 2));
  top_px = (int16_t)(VISION_FRAME_CENTER_Y_PX + target->dy - ((int16_t)target->h / 2));
  bottom_px = (int16_t)(VISION_FRAME_CENTER_Y_PX + target->dy + ((int16_t)target->h / 2));

  if ((left_px < VISION_FRAME_MARGIN_PX) ||
      (right_px > (VISION_FRAME_MAX_X_PX - VISION_FRAME_MARGIN_PX)) ||
      (top_px < VISION_FRAME_MARGIN_PX) ||
      (bottom_px > (VISION_FRAME_MAX_Y_PX - VISION_FRAME_MARGIN_PX)))
  {
    return 0U;
  }

  if ((target->dist_mm < (TRACK_TARGET_DIST_MM - TRACK_TARGET_DIST_TOL_MM)) ||
      (target->dist_mm > (TRACK_TARGET_DIST_MM + TRACK_TARGET_DIST_TOL_MM)))
  {
    return 0U;
  }

  return 1U;
}

static uint8_t VisionTargetUsable(const VisionTarget *target)
{
  if (target == NULL)
  {
    return 0U;
  }

  if ((target->found == 0U) || (AppVision_IsFresh(VISION_FRESH_TIMEOUT_MS) == 0U))
  {
    return 0U;
  }

  if ((target->conf < GRAB_MIN_CONF) ||
      (target->dist_mm < GRAB_MIN_DIST_MM) ||
      (target->dist_mm > GRAB_MAX_DIST_MM))
  {
    return 0U;
  }

  if ((target->dy < -VISION_MAX_ABS_DY_PX) ||
      (target->dy > VISION_MAX_ABS_DY_PX))
  {
    return 0U;
  }

  return 1U;
}

static uint8_t VisionTargetTrackReady(const VisionTarget *target)
{
  if (VisionTargetUsable(target) == 0U)
  {
    return 0U;
  }

  if ((target->dx < -VISION_TRACK_CENTER_TOL_PX) ||
      (target->dx > VISION_TRACK_CENTER_TOL_PX))
  {
    return 0U;
  }

  if ((target->dist_mm < (TRACK_TARGET_DIST_MM - TRACK_TARGET_DIST_TOL_MM)) ||
      (target->dist_mm > (TRACK_TARGET_DIST_MM + TRACK_TARGET_DIST_TOL_MM)))
  {
    return 0U;
  }

  return 1U;
}

static uint8_t VisionTargetDetected(const VisionTarget *target)
{
  if (target == NULL)
  {
    return 0U;
  }

  if ((target->found == 0U) || (AppVision_IsFresh(VISION_FRESH_TIMEOUT_MS) == 0U))
  {
    return 0U;
  }

  if (target->conf < 35U)
  {
    return 0U;
  }

  return 1U;
}

static uint8_t VisionTargetNeedsEdgeNudge(const VisionTarget *target)
{
  int16_t left_px;
  int16_t right_px;
  int16_t top_px;
  int16_t bottom_px;

  if (target == NULL)
  {
    return 0U;
  }

  left_px = (int16_t)(VISION_FRAME_CENTER_X_PX + target->dx - ((int16_t)target->w / 2));
  right_px = (int16_t)(VISION_FRAME_CENTER_X_PX + target->dx + ((int16_t)target->w / 2));
  top_px = (int16_t)(VISION_FRAME_CENTER_Y_PX + target->dy - ((int16_t)target->h / 2));
  bottom_px = (int16_t)(VISION_FRAME_CENTER_Y_PX + target->dy + ((int16_t)target->h / 2));

  return ((left_px < VISION_FRAME_MARGIN_PX) ||
          (right_px > (VISION_FRAME_MAX_X_PX - VISION_FRAME_MARGIN_PX)) ||
          (top_px < VISION_FRAME_MARGIN_PX) ||
          (bottom_px > (VISION_FRAME_MAX_Y_PX - VISION_FRAME_MARGIN_PX)));
}

static void ArmNudgeTargetIntoFrame(const VisionTarget *target)
{
  int16_t left_px;
  int16_t right_px;
  int16_t top_px;
  int16_t bottom_px;

  if (target == NULL)
  {
    return;
  }

  left_px = (int16_t)(VISION_FRAME_CENTER_X_PX + target->dx - ((int16_t)target->w / 2));
  right_px = (int16_t)(VISION_FRAME_CENTER_X_PX + target->dx + ((int16_t)target->w / 2));
  top_px = (int16_t)(VISION_FRAME_CENTER_Y_PX + target->dy - ((int16_t)target->h / 2));
  bottom_px = (int16_t)(VISION_FRAME_CENTER_Y_PX + target->dy + ((int16_t)target->h / 2));

  if (left_px < VISION_FRAME_MARGIN_PX)
  {
    AppMotor_SetSpeed(-TRACK_ALIGN_TURN_SPEED, TRACK_ALIGN_TURN_SPEED);
    osDelay(TRACK_ALIGN_TURN_TIME_MS);
    AppMotor_Stop();
    return;
  }

  if (right_px > (VISION_FRAME_MAX_X_PX - VISION_FRAME_MARGIN_PX))
  {
    AppMotor_SetSpeed(TRACK_ALIGN_TURN_SPEED, -TRACK_ALIGN_TURN_SPEED);
    osDelay(TRACK_ALIGN_TURN_TIME_MS);
    AppMotor_Stop();
    return;
  }

  if (top_px < VISION_FRAME_MARGIN_PX)
  {
    AppMotor_SetSpeed(-TRACK_NUDGE_SPEED, -TRACK_NUDGE_SPEED);
    osDelay(TRACK_NUDGE_TIME_MS);
    AppMotor_Stop();
    return;
  }

  if (bottom_px > (VISION_FRAME_MAX_Y_PX - VISION_FRAME_MARGIN_PX))
  {
    AppMotor_SetSpeed(TRACK_NUDGE_SPEED, TRACK_NUDGE_SPEED);
    osDelay(TRACK_NUDGE_TIME_MS);
    AppMotor_Stop();
    return;
  }
}

void StartArmTask(void *argument)
{
  (void)argument;
  ArmState state = ARM_STATE_TRACK_SEARCH;
  VisionTarget target;
  AppKinematicsTarget k_target;
  AppKinematicsPose approach_pose;
  AppKinematicsPose grab_pose;
  AppKinematicsPose push_pose;
  AppKinematicsPose lift_pose;
  uint8_t confirm_count = 0U;
  uint8_t track_ready_count = 0U;
  uint8_t has_solution = 0U;
  uint8_t arm_lost_count = 0U;

  osDelay(300U);
  ArmSetPose(CalibrationPosePulseUs, 900U);
  osDelay(1100U);
#if ARM_WIRING_TEST
  AppServo_SetPulseTime(0U, BASE_TEST_LEFT_US, 800U);
  osDelay(1000U);
  AppServo_SetPulseTime(0U, BASE_TEST_RIGHT_US, 800U);
  osDelay(1000U);
  AppServo_SetPulseTime(0U, SEARCH_DJ0_BASE_US, 800U);
  osDelay(1000U);

  k_target.x_mm = 0;
  k_target.y_mm = 180;
  k_target.z_mm = TARGET_SEARCH_Z_MM;
  k_target.grip_angle_deg = TARGET_GRIP_ANGLE_DEG;
  if (AppKinematics_SolveBest(&k_target, &approach_pose))
  {
    ArmSetKinematicsPose(&approach_pose, GRIPPER_OPEN_US, 1300U);
    osDelay(1600U);
  }

  k_target.z_mm = TARGET_GRAB_Z_MM;
  if (AppKinematics_SolveBest(&k_target, &grab_pose))
  {
    ArmSetKinematicsPose(&grab_pose, GRIPPER_OPEN_US, 1200U);
    osDelay(1500U);
    ArmSetKinematicsPose(&grab_pose, GRIPPER_CLOSE_US, 700U);
    osDelay(1000U);
  }

  k_target.z_mm = TARGET_LIFT_Z_MM;
  if (AppKinematics_SolveBest(&k_target, &lift_pose))
  {
    ArmSetKinematicsPose(&lift_pose, GRIPPER_CLOSE_US, 1200U);
    osDelay(1500U);
  }

  for (;;)
  {
    AppMotor_Stop();
    osDelay(1000U);
  }
#endif

  for (;;)
  {
    ArmStateCurrent = state;
    AppVision_GetTarget(&target);

    switch (state)
    {
      case ARM_STATE_TRACK_SEARCH:
        ArmSearchPosePulseUs[0] = ARM_SEARCH_DJ0_BASE_US;
        ArmSetArmSearchPose(1200U);
        AppServo_SetPulseTime(5U, GRIPPER_OPEN_US, 500U);
        confirm_count = 0U;
        track_ready_count = 0U;
        arm_lost_count = 0U;
        state = ARM_STATE_TRACK_SEARCH_WAIT;
        osDelay(1300U);
        break;

      case ARM_STATE_TRACK_SEARCH_WAIT:
        if (VisionTargetTrackReady(&target))
        {
          if (++track_ready_count < TRACK_READY_CONFIRM_FRAMES)
          {
            break;
          }
          ArmSearchPosePulseUs[0] = ARM_SEARCH_DJ0_BASE_US;
          ArmSetArmSearchPose(900U);
          AppMotor_Stop();
          state = ARM_STATE_ARM_SEARCH;
          track_ready_count = 0U;
          osDelay(1000U);
        }
        else
        {
          track_ready_count = 0U;
        }
        break;

      case ARM_STATE_ARM_SEARCH:
        AppServo_SetPulseTime(5U, GRIPPER_OPEN_US, 500U);
        confirm_count = 0U;
        track_ready_count = 0U;
        arm_lost_count = 0U;
        state = ARM_STATE_ARM_SEARCH_WAIT;
        break;

      case ARM_STATE_ARM_SEARCH_WAIT:
        if (VisionTargetReady(&target))
        {
          confirm_count = 1U;
          AppMotor_Stop();
          state = ARM_STATE_CONFIRM;
        }
        else if (VisionTargetDetected(&target))
        {
          arm_lost_count = 0U;
          if (VisionTargetNeedsEdgeNudge(&target))
          {
            ArmNudgeTargetIntoFrame(&target);
          }
          else if (target.dx < (VISION_GRAB_DX_MIN_PX - VISION_ARM_ALIGN_TRIGGER_MARGIN_PX))
          {
            AppMotor_SetSpeed(-TRACK_ALIGN_TURN_SPEED, TRACK_ALIGN_TURN_SPEED);
            osDelay(TRACK_ALIGN_TURN_TIME_MS);
            AppMotor_Stop();
          }
          else if (target.dx > (VISION_GRAB_DX_MAX_PX + VISION_ARM_ALIGN_TRIGGER_MARGIN_PX))
          {
            AppMotor_SetSpeed(TRACK_ALIGN_TURN_SPEED, -TRACK_ALIGN_TURN_SPEED);
            osDelay(TRACK_ALIGN_TURN_TIME_MS);
            AppMotor_Stop();
          }
          else if (target.dy < -VISION_MAX_ABS_DY_PX)
          {
            AppMotor_SetSpeed(-TRACK_NUDGE_SPEED, -TRACK_NUDGE_SPEED);
            osDelay(TRACK_NUDGE_TIME_MS);
            AppMotor_Stop();
          }
          else if (target.dy > VISION_MAX_ABS_DY_PX)
          {
            AppMotor_SetSpeed(TRACK_NUDGE_SPEED, TRACK_NUDGE_SPEED);
            osDelay(TRACK_NUDGE_TIME_MS);
            AppMotor_Stop();
          }
          else if (target.dist_mm > (TRACK_TARGET_DIST_MM + TRACK_TARGET_DIST_TOL_MM))
          {
            AppMotor_SetSpeed(TRACK_NUDGE_SPEED, TRACK_NUDGE_SPEED);
            osDelay(TRACK_NUDGE_TIME_MS);
            AppMotor_Stop();
          }
          else if (target.dist_mm < (TRACK_TARGET_DIST_MM - TRACK_TARGET_DIST_TOL_MM))
          {
            AppMotor_SetSpeed(-TRACK_NUDGE_SPEED, -TRACK_NUDGE_SPEED);
            osDelay(TRACK_NUDGE_TIME_MS);
            AppMotor_Stop();
          }
        }
        else
        {
          AppMotor_Stop();

          if (arm_lost_count < ARM_SEARCH_LOST_SWEEP_FRAMES)
          {
            arm_lost_count++;
            break;
          }

          state = ARM_STATE_TRACK_SEARCH;
        }
        break;

      case ARM_STATE_CONFIRM:
        if (VisionTargetReady(&target))
        {
          if (++confirm_count >= VISION_CONFIRM_FRAMES)
          {
            AppMotor_Stop();
            state = ARM_STATE_PREPARE;
          }
        }
        else
        {
          confirm_count = 0U;
          state = ARM_STATE_ARM_SEARCH_WAIT;
        }
        break;

      case ARM_STATE_PREPARE:
        has_solution = 0U;
        if (ArmBuildTarget(&target, TARGET_SEARCH_Z_MM, 0, &k_target) &&
            AppKinematics_SolveBest(&k_target, &approach_pose) &&
            ArmBuildTarget(&target, TARGET_GRAB_Z_MM, TARGET_GRAB_X_BIAS_MM, &k_target) &&
            AppKinematics_SolveBest(&k_target, &grab_pose) &&
            (k_target.y_mm = (int16_t)((k_target.y_mm + TARGET_PUSH_Y_OFFSET_MM > TARGET_MAX_Y_MM) ?
                                       TARGET_MAX_Y_MM : (k_target.y_mm + TARGET_PUSH_Y_OFFSET_MM)), 1) &&
            AppKinematics_SolveBest(&k_target, &push_pose) &&
            ArmBuildTarget(&target, TARGET_LIFT_Z_MM, TARGET_GRAB_X_BIAS_MM, &k_target) &&
            AppKinematics_SolveBest(&k_target, &lift_pose))
        {
          has_solution = 1U;
          ArmSetKinematicsPose(&approach_pose, GRIPPER_OPEN_US, 1300U);
          state = ARM_STATE_APPROACH;
          osDelay(1500U);
        }
        else
        {
          confirm_count = 0U;
          ArmSetArmSearchPose(1000U);
          state = ARM_STATE_ARM_SEARCH;
        }
        break;

      case ARM_STATE_APPROACH:
        if (has_solution)
        {
          ArmSetKinematicsPose(&grab_pose, GRIPPER_OPEN_US, 1000U);
          state = ARM_STATE_DESCEND;
          osDelay(1200U);
        }
        else
        {
          state = ARM_STATE_ARM_SEARCH;
        }
        break;

      case ARM_STATE_DESCEND:
        if (has_solution)
        {
          ArmSetKinematicsPose(&push_pose, GRIPPER_OPEN_US, 900U);
          state = ARM_STATE_PUSH;
          osDelay(1100U);
        }
        else
        {
          state = ARM_STATE_ARM_SEARCH;
        }
        break;

      case ARM_STATE_PUSH:
        if (has_solution)
        {
          ArmSetKinematicsPose(&push_pose, GRIPPER_CLOSE_US, 700U);
          AppMotor_Stop();
          state = ARM_STATE_GRIP;
          osDelay(900U);
        }
        else
        {
          state = ARM_STATE_ARM_SEARCH;
        }
        break;

      case ARM_STATE_GRIP:
        AppMotor_Stop();
        if (has_solution)
        {
          ArmSetKinematicsPose(&lift_pose, GRIPPER_CLOSE_US, 1200U);
          state = ARM_STATE_LIFT;
          osDelay(1400U);
        }
        else
        {
          state = ARM_STATE_HOLD;
        }
        break;

      case ARM_STATE_LIFT:
        state = ARM_STATE_HOLD;
        break;

      case ARM_STATE_HOLD:
        AppMotor_Stop();
        osDelay(1000U);
      default:
        break;
    }

    osDelay(50);
  }
}

void StartTrackTask(void *argument)
{
  (void)argument;
  VisionTarget target;
  static uint8_t lost_count = 0U;

  for (;;)
  {
    AppVision_GetTarget(&target);

    if ((ArmStateCurrent == ARM_STATE_TRACK_SEARCH) ||
        (ArmStateCurrent == ARM_STATE_TRACK_SEARCH_WAIT))
    {
      if (VisionTargetDetected(&target))
      {
        lost_count = 0U;
        if (target.dx < -VISION_TRACK_CENTER_TOL_PX)
        {
          AppMotor_SetSpeed(-TRACK_ALIGN_TURN_SPEED, TRACK_ALIGN_TURN_SPEED);
          osDelay(TRACK_ALIGN_TURN_TIME_MS);
          AppMotor_Stop();
        }
        else if (target.dx > VISION_TRACK_CENTER_TOL_PX)
        {
          AppMotor_SetSpeed(TRACK_ALIGN_TURN_SPEED, -TRACK_ALIGN_TURN_SPEED);
          osDelay(TRACK_ALIGN_TURN_TIME_MS);
          AppMotor_Stop();
        }
        else if (target.dist_mm > (TRACK_TARGET_DIST_MM + TRACK_TARGET_DIST_TOL_MM))
        {
          AppMotor_SetSpeed(-TRACK_FORWARD_SPEED, -TRACK_FORWARD_SPEED);
          osDelay(TRACK_MOVE_TIME_MS);
          AppMotor_Stop();
        }
        else if (target.dist_mm < (TRACK_TARGET_DIST_MM - TRACK_TARGET_DIST_TOL_MM))
        {
          AppMotor_SetSpeed(TRACK_BACKWARD_SPEED, TRACK_BACKWARD_SPEED);
          osDelay(TRACK_MOVE_TIME_MS);
          AppMotor_Stop();
        }
        else
        {
          AppMotor_Stop();
        }
      }
      else
      {
        if (lost_count < TRACK_LOST_HOLD_FRAMES)
        {
          lost_count++;
        }
        else
        {
          AppMotor_SetSpeed(-TRACK_SEARCH_TURN_SPEED, TRACK_SEARCH_TURN_SPEED);
        }
      }
    }
    else
    {
      lost_count = 0U;
      AppMotor_Stop();
    }

    osDelay(80);
  }
}

void StartLedTask(void *argument)
{
  (void)argument;
  VisionTarget target;

  for (;;)
  {
    HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
    AppVision_GetTarget(&target);
    if (target.found && AppVision_IsFresh(VISION_FRESH_TIMEOUT_MS))
    {
      osDelay(120);
    }
    else
    {
      osDelay(500);
    }
  }
}

void StartVisionTask(void *argument)
{
  (void)argument;

  AppVision_Init();

  for (;;)
  {
    osDelay(20);
  }
}

void vApplicationMallocFailedHook(void)
{
  Error_Handler();
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
  (void)xTask;
  (void)pcTaskName;
  Error_Handler();
}

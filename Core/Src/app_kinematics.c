#include "app_kinematics.h"
#include <math.h>
#include <string.h>

#define ARM_LINK_12_MM 105.0f
#define ARM_LINK_23_MM 88.0f
#define ARM_LINK_3_GRIP_MM 155.0f

#define BASE_CENTER_US 1500.0f
#define SHOULDER_CENTER_US 1500.0f
#define ELBOW_CENTER_US 1500.0f
#define WRIST_CENTER_US 1500.0f

#define SERVO_US_PER_DEG (2000.0f / 270.0f)
#define DEG_TO_RAD 0.01745329252f
#define RAD_TO_DEG 57.295779513f

#define BASE_MIN_DEG -95.0f
#define BASE_MAX_DEG 95.0f
#define SHOULDER_MIN_DEG -125.0f
#define SHOULDER_MAX_DEG 125.0f
#define ELBOW_MIN_DEG -135.0f
#define ELBOW_MAX_DEG 135.0f
#define WRIST_MIN_DEG -135.0f
#define WRIST_MAX_DEG 135.0f

static float ClampFloat(float value, float low, float high)
{
  if (value < low)
  {
    return low;
  }
  if (value > high)
  {
    return high;
  }
  return value;
}

uint16_t AppKinematics_ClampPulse(uint16_t pulse_us)
{
  if (pulse_us < APP_SERVO_MIN_US)
  {
    return APP_SERVO_MIN_US;
  }
  if (pulse_us > APP_SERVO_MAX_US)
  {
    return APP_SERVO_MAX_US;
  }
  return pulse_us;
}

static uint16_t PulseFromFloat(float pulse)
{
  if (pulse < (float)APP_SERVO_MIN_US)
  {
    return APP_SERVO_MIN_US;
  }
  if (pulse > (float)APP_SERVO_MAX_US)
  {
    return APP_SERVO_MAX_US;
  }
  return (uint16_t)(pulse + 0.5f);
}

static uint8_t AngleInRange(float angle, float low, float high)
{
  return (angle >= low) && (angle <= high);
}

uint8_t AppKinematics_Solve(const AppKinematicsTarget *target, AppKinematicsPose *pose)
{
  float x;
  float y;
  float z;
  float alpha;
  float base_deg;
  float planar_y;
  float wrist_y;
  float wrist_z;
  float reach2;
  float reach;
  float cos_elbow_inner;
  float elbow_inner;
  float elbow_deg;
  float shoulder_deg;
  float wrist_deg;
  float cos_shoulder;
  float shoulder_offset;

  if ((target == NULL) || (pose == NULL))
  {
    return 0U;
  }

  x = (float)target->x_mm;
  y = (float)target->y_mm;
  z = (float)target->z_mm;
  alpha = (float)target->grip_angle_deg;

  if (y < 20.0f)
  {
    return 0U;
  }

  base_deg = atan2f(x, y) * RAD_TO_DEG;
  if (!AngleInRange(base_deg, BASE_MIN_DEG, BASE_MAX_DEG))
  {
    return 0U;
  }

  planar_y = sqrtf((x * x) + (y * y));
  wrist_y = planar_y - (ARM_LINK_3_GRIP_MM * cosf(alpha * DEG_TO_RAD));
  wrist_z = z - (ARM_LINK_3_GRIP_MM * sinf(alpha * DEG_TO_RAD));

  reach2 = (wrist_y * wrist_y) + (wrist_z * wrist_z);
  reach = sqrtf(reach2);
  if ((reach < 20.0f) || (reach > (ARM_LINK_12_MM + ARM_LINK_23_MM)))
  {
    return 0U;
  }
  if (reach < fabsf(ARM_LINK_12_MM - ARM_LINK_23_MM))
  {
    return 0U;
  }

  cos_shoulder = ((ARM_LINK_12_MM * ARM_LINK_12_MM) + reach2 -
                  (ARM_LINK_23_MM * ARM_LINK_23_MM)) /
                 (2.0f * ARM_LINK_12_MM * reach);
  if ((cos_shoulder < -1.0f) || (cos_shoulder > 1.0f))
  {
    return 0U;
  }

  shoulder_offset = acosf(ClampFloat(cos_shoulder, -1.0f, 1.0f)) * RAD_TO_DEG;
  shoulder_deg = (atan2f(wrist_z, wrist_y) * RAD_TO_DEG) + shoulder_offset;

  cos_elbow_inner = ((ARM_LINK_12_MM * ARM_LINK_12_MM) +
                     (ARM_LINK_23_MM * ARM_LINK_23_MM) - reach2) /
                    (2.0f * ARM_LINK_12_MM * ARM_LINK_23_MM);
  if ((cos_elbow_inner < -1.0f) || (cos_elbow_inner > 1.0f))
  {
    return 0U;
  }

  elbow_inner = acosf(ClampFloat(cos_elbow_inner, -1.0f, 1.0f)) * RAD_TO_DEG;
  elbow_deg = 180.0f - elbow_inner;
  wrist_deg = alpha - shoulder_deg + elbow_deg;

  if (!AngleInRange(shoulder_deg - 90.0f, SHOULDER_MIN_DEG, SHOULDER_MAX_DEG) ||
      !AngleInRange(elbow_deg, ELBOW_MIN_DEG, ELBOW_MAX_DEG) ||
      !AngleInRange(wrist_deg, WRIST_MIN_DEG, WRIST_MAX_DEG))
  {
    return 0U;
  }

  memset(pose, 0, sizeof(*pose));
  pose->pulse[0] = PulseFromFloat(BASE_CENTER_US - (base_deg * SERVO_US_PER_DEG));
  pose->pulse[1] = PulseFromFloat(SHOULDER_CENTER_US + ((shoulder_deg - 90.0f) * SERVO_US_PER_DEG));
  pose->pulse[2] = PulseFromFloat(ELBOW_CENTER_US + (elbow_deg * SERVO_US_PER_DEG));
  pose->pulse[3] = PulseFromFloat(WRIST_CENTER_US - (wrist_deg * SERVO_US_PER_DEG));
  pose->pulse[4] = APP_SERVO_MID_US;
  pose->pulse[5] = APP_SERVO_MIN_US;

  return 1U;
}

uint8_t AppKinematics_SolveBest(const AppKinematicsTarget *target, AppKinematicsPose *pose)
{
  AppKinematicsTarget trial;

  if ((target == NULL) || (pose == NULL))
  {
    return 0U;
  }

  trial = *target;
  for (int16_t angle = target->grip_angle_deg; angle >= -80; angle--)
  {
    trial.grip_angle_deg = angle;
    if (AppKinematics_Solve(&trial, pose))
    {
      return 1U;
    }
  }

  for (int16_t angle = target->grip_angle_deg + 1; angle <= -15; angle++)
  {
    trial.grip_angle_deg = angle;
    if (AppKinematics_Solve(&trial, pose))
    {
      return 1U;
    }
  }

  return 0U;
}

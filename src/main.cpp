#include <Arduino.h>
#include <micro_ros_platformio.h>
#include <WiFi.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <geometry_msgs/msg/twist.h>
#include "motors.h"
#include "secrets.h"

rcl_subscription_t cmd_vel_sub;
geometry_msgs__msg__Twist cmd_vel_msg;
rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;

#define RCCHECK(fn)                                                        \
    {                                                                      \
        rcl_ret_t rc = fn;                                                 \
        if (rc != RCL_RET_OK)                                              \
        {                                                                  \
            Serial.printf("RCL error %d at line %d\n", (int)rc, __LINE__); \
            delay(2000);                                                   \
            ESP.restart();                                                 \
        }                                                                  \
    }

const unsigned long CMD_TIMEOUT_MS = 500;
volatile unsigned long last_cmd_ms = 0;

void cmd_vel_callback(const void *msgin)
{
    last_cmd_ms = millis();
    const geometry_msgs__msg__Twist *msg = (const geometry_msgs__msg__Twist *)msgin;

    const float DEAD = 0.05f;  // ignore tiny values
    float vx = msg->linear.x;  // forward/back
    float wz = msg->angular.z; // yaw rate, +CCW = left

    bool fwd = vx > DEAD;
    bool back = vx < -DEAD;
    bool left = wz > DEAD;
    bool right = wz < -DEAD;

    // Arc movement: combine drive + turn by stopping the inner wheel
    if (fwd && left)
    {
        setMotor(Motor::RIGHT, Direction::FWD);
        setMotor(Motor::LEFT, Direction::STOP);
    }
    else if (fwd && right)
    {
        setMotor(Motor::LEFT, Direction::FWD);
        setMotor(Motor::RIGHT, Direction::STOP);
    }
    else if (back && left)
    {
        setMotor(Motor::RIGHT, Direction::BACK);
        setMotor(Motor::LEFT, Direction::STOP);
    }
    else if (back && right)
    {
        setMotor(Motor::LEFT, Direction::BACK);
        setMotor(Motor::RIGHT, Direction::STOP);
    }
    else if (fwd)
    {
        moveForward();
    }
    else if (back)
    {
        moveBackward();
    }
    else if (left)
    {
        turnLeft();
    } // in-place CCW
    else if (right)
    {
        turnRight();
    } // in-place CW
    else
    {
        stopMotors();
    }
}

void setup()
{
    Serial.begin(115200);
    delay(500);

    initMotors();

    IPAddress agent_ip;
    agent_ip.fromString(AGENT_IP);

    set_microros_wifi_transports(
        (char *)WIFI_SSID,
        (char *)WIFI_PASS,
        agent_ip,
        AGENT_PORT);
    delay(2000);

    Serial.println("micro-ROS WiFi transport initialized");
    Serial.print("MAC: ");
    Serial.println(WiFi.macAddress());
    Serial.print("IP:  ");
    Serial.println(WiFi.localIP());

    allocator = rcl_get_default_allocator();
    RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
    RCCHECK(rclc_node_init_default(&node, "robochief_base", "", &support));

    RCCHECK(rclc_subscription_init_default(
        &cmd_vel_sub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
        "cmd_vel"));

    RCCHECK(rclc_executor_init(&executor, &support.context, 1, &allocator));
    RCCHECK(rclc_executor_add_subscription(
        &executor, &cmd_vel_sub, &cmd_vel_msg,
        &cmd_vel_callback, ON_NEW_DATA));

    Serial.println("Subscribed to /cmd_vel");
}

void loop()
{
    rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
    if (millis() - last_cmd_ms > CMD_TIMEOUT_MS)
    {
        stopMotors();
    }
}
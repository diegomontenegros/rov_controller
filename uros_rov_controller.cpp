#include <hardware/gpio.h>
#include <hardware/pwm.h>
#include <hardware/irq.h>
#include <pico/stdlib.h>
#include <math.h>
#include <map>

#include "pico_uart_transports.h"
#include <hardware/clocks.h>

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>

#include <geometry_msgs/msg/twist.h>
#include <std_msgs/msg/int32.h>
#include <std_msgs/msg/float32.h>

//Codigo para control de motor paso a paso y lectura de sensores

// ================================
// Inversión lógica global
// ================================
#define INVERT_GPIO(value)   (!(value))               // invierte valores digitales
#define INVERT_PWM(value, wrap)  ((wrap) - (value))   // invierte duty PWM

// Define GPIO for the SERVO and UART baud rate
#define SERVO_PIN 18

#define PI 3.14159265358979323846
const uint64_t ds = 1;

void init_pwm(uint pin) {
    gpio_set_function(pin, GPIO_FUNC_PWM);
    // Find which slice is connected to the GPIO pin
    uint slice_num = pwm_gpio_to_slice_num(pin);

    // Set the clock divisor (to slow down the PWM clock to match servo requirements)
    pwm_set_clkdiv(slice_num, 64.0);  // Set clock divisor to 64
    
    // Set the wrap value for a 50 Hz PWM signal
    // 1 / (50 Hz) = 0.02 s = 20 ms
    // 39060 = 20 ms / (1 / 125 MHz) / 65536
    // 39060 is the maximum value that can be set for the wrap register
    pwm_set_wrap(slice_num, 39060);
    
    // Set the initial position of the servo (0 degrees, corresponding to 1.0 ms pulse width)
    pwm_set_chan_level(slice_num, pwm_gpio_to_channel(SERVO_PIN), 1953); 

    // Enable PWM output
    pwm_set_enabled(slice_num, true);
}
class Motor{
private:
    const uint MOTOR_PIN;  // PWM pin for speed control
    const uint MOTOR_IN1;  // Motor direction pin 1
    const uint MOTOR_IN2;  // Motor direction pin 2

    uint pwmSlice;  // PWM slice for motor control
    uint slice_chan;
    uint pwmChannel;

public: 
    Motor(uint MOTOR_PIN, uint MOTOR_IN1, uint MOTOR_IN2)
        : MOTOR_PIN(MOTOR_PIN), MOTOR_IN1(MOTOR_IN1), MOTOR_IN2(MOTOR_IN2) {

        // Initialize motor driver pins
        gpio_init(MOTOR_IN1);
        gpio_init(MOTOR_IN2);
        gpio_set_dir(MOTOR_IN1, GPIO_OUT);
        gpio_set_dir(MOTOR_IN2, GPIO_OUT);

        // Set up PWM for speed control
        gpio_set_function(MOTOR_PIN, GPIO_FUNC_PWM);
        pwmSlice = pwm_gpio_to_slice_num(MOTOR_PIN);
        slice_chan = pwm_gpio_to_channel(MOTOR_PIN);
        pwmChannel = pwm_gpio_to_channel(MOTOR_PIN);
        pwm_set_wrap(pwmSlice, 12499); 
        pwm_set_chan_level(pwmSlice, slice_chan, 0);
        pwm_set_enabled(pwmSlice, true);

    }
    // Method to control motor speed and direction
    void set_motor(float control_action) {

        // Set direction pins based on sign of control action
        if (control_action > 0) {
            gpio_put(MOTOR_IN1, 1);
            gpio_put(MOTOR_IN2, 0);
        } else if (control_action < 0) {
            gpio_put(MOTOR_IN1, 0);
            gpio_put(MOTOR_IN2, 1);
        } else {
            gpio_put(MOTOR_IN1, 0);
            gpio_put(MOTOR_IN2, 0);
        }

        // Set PWM duty cycle based on magnitude of control action
        uint16_t pwm_value = (uint16_t)(fabs(control_action) * 12499.0f / 100.0f);
        pwm_set_chan_level(pwmSlice, pwmChannel, INVERT_PWM(pwm_value, 12499));
    }
};

// Motor class with two encoder pins (A and B) for each motor
class Stepper_Motor {
private:
    const uint LED_PIN ;
    const uint MOTOR_A_IN1;  // Motor direction pin 1
    const uint MOTOR_A_IN2;  // Motor direction pin 2
    const uint ENABLE_PWM_A; // PWM pin for CURRENT control A
    const uint MOTOR_B_IN1;
    const uint MOTOR_B_IN2;
    const uint ENABLE_PWM_B;

    uint pwmSlice_a;  // PWM slice for motor control
    uint slice_chan_a;
    uint pwmChannel_a;

    uint pwmSlice_b;  // PWM slice for motor control
    uint slice_chan_b;
    uint pwmChannel_b;

    int paso = 0; // Current step for stepper motor

    const uint STEP_PER_REV = 200;  // Steps per revolution for stepper motor

    // Map to store motor instances by encoder pins
    static std::map<uint, Stepper_Motor*> motor_map;
    // Maximum RPM limit
    const static  int RPM_MAX = 200;

    void energizar(bool in1a, bool in2a, bool in1b, bool in2b) {
        gpio_put(MOTOR_A_IN1, in1a);
        gpio_put(MOTOR_A_IN2, in2a);
        gpio_put(MOTOR_B_IN1, in1b);
        gpio_put(MOTOR_B_IN2, in2b);
    }

public:
    // Constructor to initialize the motor with pins and settings
    Stepper_Motor(uint LED_PIN, uint MOTOR_A_IN1, uint MOTOR_A_IN2, uint MOTOR_B_IN1, 
          uint MOTOR_B_IN2, uint step_per_rev = 200, uint ENABLE_PWM_A = 0, uint ENABLE_PWM_B = 0)
        : LED_PIN(LED_PIN), MOTOR_A_IN1(MOTOR_A_IN1), MOTOR_A_IN2(MOTOR_A_IN2), 
          MOTOR_B_IN1(MOTOR_B_IN1), MOTOR_B_IN2(MOTOR_B_IN2),
          STEP_PER_REV(step_per_rev), ENABLE_PWM_A(ENABLE_PWM_A), ENABLE_PWM_B(ENABLE_PWM_B) {

        // Initialize motor driver pins
        gpio_init(LED_PIN);
        gpio_set_dir(LED_PIN, GPIO_OUT);
        gpio_put(LED_PIN, 0);

        gpio_init(MOTOR_A_IN1);
        gpio_init(MOTOR_A_IN2);
        gpio_init(MOTOR_B_IN1);
        gpio_init(MOTOR_B_IN2);
        gpio_set_dir(MOTOR_A_IN1, GPIO_OUT);
        gpio_set_dir(MOTOR_A_IN2, GPIO_OUT);
        gpio_set_dir(MOTOR_B_IN1, GPIO_OUT);
        gpio_set_dir(MOTOR_B_IN2, GPIO_OUT);

        // Set up PWM for speed control
        gpio_set_function(ENABLE_PWM_A, GPIO_FUNC_PWM);
        pwmSlice_a = pwm_gpio_to_slice_num(ENABLE_PWM_A);
        slice_chan_a = pwm_gpio_to_channel(ENABLE_PWM_A);
        pwmChannel_a = pwm_gpio_to_channel(ENABLE_PWM_A);
        pwm_set_wrap(pwmSlice_a, 12499); 
        pwm_set_chan_level(pwmSlice_a, slice_chan_a, 0);
        pwm_set_enabled(pwmSlice_a, true);

        gpio_set_function(ENABLE_PWM_B, GPIO_FUNC_PWM);
        pwmSlice_b = pwm_gpio_to_slice_num(ENABLE_PWM_B);
        slice_chan_b = pwm_gpio_to_channel(ENABLE_PWM_B);
        pwmChannel_b = pwm_gpio_to_channel(ENABLE_PWM_B);
        pwm_set_wrap(pwmSlice_b, 12499);
        pwm_set_chan_level(pwmSlice_b, slice_chan_b, 0);
        pwm_set_enabled(pwmSlice_b, true);

    }

    float rad_act = 0.0f;
    int cont_pasos = 0.0f;

    void step(float vel_stepper) {
        if (vel_stepper >= 0) {
            // Secuencia para avance
            switch (paso) {
                case 0: energizar(1, 0, 1, 0); break;
                case 1: energizar(0, 1, 1, 0); break;
                case 2: energizar(0, 1, 0, 1); break;
                case 3: energizar(1, 0, 0, 1); break;
            }
            cont_pasos++;
            paso = (paso + 1) % 4; // avanzar índice
        } else {
            // Misma secuencia pero retrocediendo el índice para invertir dirección
            switch (paso) {
                case 0: energizar(1, 0, 1, 0); break;
                case 1: energizar(0, 1, 1, 0); break;
                case 2: energizar(0, 1, 0, 1); break;
                case 3: energizar(1, 0, 0, 1); break;
            }
            cont_pasos--;
            paso = (paso + 3) % 4; // retroceder índice (equivale a paso-1 mod 4)
        }
    }
    void set_pwm(uint64_t value){
        // Set PWM duty cycle based on magnitude of control action
        pwm_set_chan_level(pwmSlice_a, pwmChannel_a, value);
        pwm_set_chan_level(pwmSlice_b, pwmChannel_b, value);
    }
    void shutdown() {
        energizar(0, 0, 0, 0); // Desenergizar todas las bobinas
    }

    void calculate_delay(float rpm,float* delay) {
        if (rpm != 0){
        *delay = 1/(fabs(rpm)*STEP_PER_REV/60)*1000; // delay in milliseconds
        }
        else {
            *delay = 1000.0f; // Large delay when rpm is zero
        }
    }
    float calculate_revs() {
        return (float)cont_pasos / STEP_PER_REV;
    }

        // Toggle the onboard LED for indication
    void toggleLED() {
        gpio_put(LED_PIN, !gpio_get(LED_PIN));
    }
};

// Initialize the static motor map
std::map<uint, Stepper_Motor*> Stepper_Motor::motor_map;

Stepper_Motor s_motor(25, 6, 7, 8, 10, 200, 9, 11);
Motor motor1(13, 17, 12); // PWM pin, IN1, IN2
Motor motor2(14, 16, 15); 

// Declare a global publisher instance
rcl_publisher_t publisher;
geometry_msgs__msg__Twist apos_msg; // Declare a global Int32 message to publish

rcl_subscription_t subscriber; // Subscriber for pos setpoint
geometry_msgs__msg__Twist control_msg; // Message for pos setpoint

float delay_ms = 5.0f; // Delay between steps in milliseconds

// Function to map a value from one range to another
float map(float x, float in_min, float in_max, float out_min, float out_max) {
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

void set_servo_angle(float height) {
    height = map(height, 0, 1, 1953, 3906);
    // Ensure angle is within bounds
    if (height < 1953) height = 1953;
    if (height > 3906) height = 3906;

    // Set the PWM duty cycle to change Servo Position
        uint slice_num = pwm_gpio_to_slice_num(SERVO_PIN);
        uint32_t h_value = (uint32_t)height;
        pwm_set_chan_level(slice_num, pwm_gpio_to_channel(SERVO_PIN), INVERT_PWM(h_value, 39060));
}

float desired_vel1 = 0.0f; 
float desired_vel2 = 0.0f; 
float desired_vel_stepper = 0.0f;
float servo_height = 0.0f;
// pwm = 70% duty cycle
float pwm_value = 12499.0f * 0.7f;
void command_callback(const void * msgin) {
    const geometry_msgs__msg__Twist * twist_msg_const = (const geometry_msgs__msg__Twist *)msgin;

    // Setpoint for the desired RPM
    desired_vel1 = twist_msg_const->linear.x;
    desired_vel2 = twist_msg_const->linear.y;
    desired_vel_stepper = twist_msg_const->linear.z;
    servo_height = twist_msg_const->angular.x;
}

uint64_t tiempo_anterior = 0;
uint64_t tiempo_anterior_servo = 0;
uint64_t us_now = 0;
bool servo_state = false;
int servo_wait = 1000; // milliseconds
// Timer callback to calculate and publish motor data
void timer_callback(rcl_timer_t *timer, int64_t last_call_time) { 

    us_now = to_us_since_boot(get_absolute_time());
    if (us_now - tiempo_anterior_servo >= (uint64_t)(servo_wait * 1000)) {
        if (servo_state == false and servo_height != 0.0f){
        set_servo_angle(1.0f);
        servo_state = true;
        tiempo_anterior_servo = us_now;
        } else if (servo_state == true and servo_height != 0.0f){
        set_servo_angle(0.0f);
        servo_state = false;
        tiempo_anterior_servo = us_now;
        }
    }
    s_motor.calculate_delay(desired_vel_stepper, &delay_ms);

    uint64_t delay_us = (uint64_t)(delay_ms * 1000.0f); // ms -> us

    if (delay_ms < 1000.0f) {
        // solo hacer pasos si ha pasado el tiempo necesario
        if ((us_now - tiempo_anterior) >= delay_us and s_motor.cont_pasos <= 0 and s_motor.cont_pasos >= -9570) {
            s_motor.step(desired_vel_stepper);
            tiempo_anterior = us_now;
        } else if (s_motor.cont_pasos < -9570 and desired_vel_stepper > 0) {
            s_motor.step(desired_vel_stepper);
            tiempo_anterior = us_now;
        } else if (s_motor.cont_pasos > 0 and desired_vel_stepper < 0) {
            s_motor.step(desired_vel_stepper);
            tiempo_anterior = us_now;
        }
            
    } else {
        // velocidad cero: actualizar tiempo anterior para evitar burst cuando se reanude
        tiempo_anterior = us_now;
    }
    motor1.set_motor(desired_vel1);
    motor2.set_motor(desired_vel2);

    // publicar siempre el estado, incluso cuando la velocidad es cero
    apos_msg.linear.x = float(s_motor.cont_pasos);
    apos_msg.linear.y = s_motor.calculate_revs();
    apos_msg.angular.x = desired_vel1;
    apos_msg.angular.y = desired_vel2;
    apos_msg.angular.z = float(servo_state);
    rcl_ret_t ret2 = rcl_publish(&publisher, &apos_msg, NULL);
    if (ret2 != RCL_RET_OK) {
        printf("rcl_publish error: %d\n", (int)ret2);
    }
}

int main() {
    //stdio_init_all();  // Initialize standard I/O (for debugging)
    
    rmw_uros_set_custom_transport(
        true,
        NULL,
        pico_serial_transport_open,
        pico_serial_transport_close,
        pico_serial_transport_write,
        pico_serial_transport_read
    );

    // Initialize ROS2 components
    rcl_timer_t timer;
    rcl_node_t node;
    rcl_allocator_t allocator = rcl_get_default_allocator();
    rclc_support_t support;
    rclc_executor_t executor;

    rcl_ret_t ret = rmw_uros_ping_agent(1000, 120);  // Wait for the Micro-ROS agent
    if (ret != RCL_RET_OK) {
        printf("Failed to connect to Micro-ROS agent.\n");
        return ret;
    }
    s_motor.toggleLED(); // Indicate successful connection
    // Initialize support and node
    rclc_support_init(&support, 0, NULL, &allocator);
    rclc_node_init_default(&node, "pico_node", "", &support);

    s_motor.set_pwm(INVERT_PWM((uint32_t)pwm_value, 12499));
    init_pwm(SERVO_PIN);
    tiempo_anterior = to_us_since_boot(get_absolute_time());

    rclc_publisher_init_default(
        &publisher,                                // Publisher handle
        &node,                                     // Associated node
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), // Type support
        "actual_pos"                           // ROS 2 topic name
    );
    // Create a timer that triggers every 1ms
    rclc_timer_init_default(
        &timer,              // Timer handle
        &support,            // Support structure
        RCL_MS_TO_NS(ds),  // Duration in nanoseconds
        timer_callback       // Function to execute
    );
    // Initialize the subscriber to receive Twist messages
    rclc_subscription_init_default(
        &subscriber,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
        "cmd_vel_joy_modified"
    );
    
    geometry_msgs__msg__Twist__init(&control_msg);
    geometry_msgs__msg__Twist__init(&apos_msg);
    // Initialize executor with one handle (our timer)
    rclc_executor_init(&executor, &support.context, 3, &allocator);
    rclc_executor_add_subscription(&executor, &subscriber, &control_msg, &command_callback, ON_NEW_DATA);
    // Add the timer to the executor for periodic execution
    rclc_executor_add_timer(&executor, &timer);

    while (true) {

        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100));
    }

    return 0;
}

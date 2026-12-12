#include <sys/ioctl.h>
#include "linux/i2c-dev.h"
#include "rclcpp/rclcpp.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <boost/date_time/posix_time/posix_time.hpp>
#include "rosrider_interfaces/msg/diagnostics.hpp"

#include <tf2_ros/transform_broadcaster.h>
#include <rcl/timer.h>
#include <algorithm>
#include <cmath>

#ifdef __cplusplus
extern "C"{
#endif

#include "i2c_hal.h"
#include "rosrider.h"
#include "util.h"

#ifdef __cplusplus
}
#endif

#define MAX_I2C_READ_FAIL 512
#define MAX_I2C_CHECKSUM_FAIL 512

// poll lock gains. limits are a fraction of the poll period
#define POLL_LOCK_KP 0.1
#define POLL_LOCK_KI 0.002
#define POLL_LOCK_SLEW 0.02             // most the phase moves in one poll: 2 ms at 10 hz
#define POLL_LOCK_DRIFT 0.0005          // most clock drift it learns: 500 ppm
#define POLL_LOCK_NEAR 0.02             // this close counts as locked, and the drift is learned
#define POLL_LOCK_COUNT 20              // polls in a row to call it locked, or lost
#define POLL_LAG_MAX 0.4                // lag limit. the phase error wraps at half a period

// odometry: how far seq may be from our own clock, in updates
#define SEQ_TIME_TOLERANCE 2

using namespace std;
using std::placeholders::_1;

const std::string i2c_filename = "/dev/i2c-1";

int16_t cs_left_scaled;
int16_t cs_right_scaled;

class ROSRider : public rclcpp::Node {

	public:

		ROSRider() : Node("rosrider_node") {

		    rclcpp::on_shutdown([this]() {
                if(ros2rpi_config > 0) {
                    // procedure to hibernate and hat off runs only if ros2rpi_config > 0
                    send_sysctl(fd, 0x05);       // system hibernate
                    send_hat_command(fd, 0x0);   // hatoff
                }
            });

            // uint8 parameters
            for(uint8_t i = 0; i < SIZE_PARAMS_UINT8; i++) {
                this->declare_parameter(names_uint8[i], params_uint8[i]);
                params_uint8[i] = this->get_parameter(names_uint8[i]).as_int();
            }

            // uint16 parameters
            for(uint8_t i = 0; i < SIZE_PARAMS_UINT16; i++) {
                this->declare_parameter(names_uint16[i], params_uint16[i]);
                params_uint16[i] = this->get_parameter(names_uint16[i]).as_int();
            }

            // int16 parameters
            for(uint8_t i = 0; i < SIZE_PARAMS_INT16; i++) {
                this->declare_parameter(names_int16[i], params_int16[i]);
                params_int16[i] = this->get_parameter(names_int16[i]).as_int();
            }

            // uint32 parameters
            for(uint8_t i = 0; i < SIZE_PARAMS_UINT32; i++) {
                this->declare_parameter(names_uint32[i], (int64_t) params_uint32[i]);
                params_uint32[i] = this->get_parameter(names_uint32[i]).as_int();
            }

            // float parameters
            for(uint8_t i = 0; i < SIZE_PARAMS_FLOAT; i++) {
                this->declare_parameter(names_float[i], params_float[i]);
                params_float[i] = this->get_parameter(names_float[i]).as_double();
            }

            // bool parameters
            for(uint8_t i = 0; i < SIZE_PARAMS_BOOL; i++) {
                this->declare_parameter(names_bool[i], params_bool[i]);
                params_bool[i] = this->get_parameter(names_bool[i]).as_bool();
            }

			// local parameters
			this->declare_parameter("I2C_ENABLED", true);
		    this->declare_parameter("ODOM_FRAME_ID", "odom");
		    this->declare_parameter("BASE_FRAME_ID", "base_footprint");	  
		    this->declare_parameter("BROADCAST_TF2", true);
		    this->declare_parameter("PUB_ODOMETRY", true);
		    this->declare_parameter("PUB_JOINTS", true); 
		    this->declare_parameter("PUB_DIAGNOSTICS", true); 
		    this->declare_parameter("DEBUG", false);
		    this->declare_parameter("ROS2RPI_CONFIG", 0x0);
		    this->declare_parameter("CMD_VEL_TOPIC", "cmd_vel");
		    this->declare_parameter("POLL_LOCK", false);
		    this->declare_parameter("POLL_LAG_MS", 20.0);

		    // cached parameters
		    i2c_enabled = this->get_parameter("I2C_ENABLED").as_bool();
		    odom_frame_id = this->get_parameter("ODOM_FRAME_ID").as_string();
	        base_frame_id = this->get_parameter("BASE_FRAME_ID").as_string();
		    broadcast_tf2 = this->get_parameter("BROADCAST_TF2").as_bool();
		    pub_odometry = this->get_parameter("PUB_ODOMETRY").as_bool();
		    pub_joints = this->get_parameter("PUB_JOINTS").as_bool(); 
		    pub_diagnostics = this->get_parameter("PUB_DIAGNOSTICS").as_bool();  
		    debug_mode = this->get_parameter("DEBUG").as_bool();
		    ros2rpi_config = this->get_parameter("ROS2RPI_CONFIG").as_int();
		    cmd_vel_topic = this->get_parameter("CMD_VEL_TOPIC").as_string();
			
			// i2c-init
			if(i2c_enabled) {

				if((fd = open(i2c_filename.c_str(), O_RDWR)) < 0) {
			    	RCLCPP_ERROR(this->get_logger(), "Failed to open the I2C bus. Error code: %d", fd);
			        exit(0);
			    }

			    if(ioctl(fd, I2C_TIMEOUT, 3) < 0) {
					RCLCPP_ERROR(this->get_logger(), "Failed to set I2C_TIMEOUT");
			    }

			    if(ioctl(fd, I2C_RETRIES, 2) < 0) {
					RCLCPP_ERROR(this->get_logger(), "Failed to set I2C_RETRIES");
			    }

                // turn on hat with: PSEL_3V3_A, PSEL_3V3_B, PSEL_LIDAR, LIDAR_TX_ON
                if(ros2rpi_config > 0) {
                    send_hat_command(fd, ros2rpi_config);
                    rclcpp::sleep_for(100ms);
                }

                send_posix_time(fd);

                // allow board to power up
		        rclcpp::sleep_for(1000ms);

			    if((rv = ioctl(fd, I2C_SLAVE, params_uint8[PARAM_I2C_ADDRESS])) < 0) {
			    	RCLCPP_ERROR(this->get_logger(), "Failed to acquire bus access and/or talk to device. Error code: %d", fd);
			        exit(0);
			    }

			    rv = read_status(fd);
			    if(rv != 0) {
			    	RCLCPP_ERROR(this->get_logger(), "Initial READ_STATUS Failed. Error code: %s", strerror(rv));
			    	exit(0);
			    }

				// send params to device
			    ParameterResult send_parameter_result = send_parameters();

			    if(send_parameter_result.write_error_count > 0) {
			    	RCLCPP_INFO(this->get_logger(), "Parameter Write Error Count: %d", send_parameter_result.write_error_count);
			    	exit(0);
			    }
			    if(send_parameter_result.checksum_error_count > 0) {
			    	RCLCPP_INFO(this->get_logger(), "Parameter Checksum Error Count: %d", send_parameter_result.checksum_error_count);
			    	exit(0);
			    }
			    if(send_parameter_result.default_error_count > 0) {
			    	RCLCPP_INFO(this->get_logger(), "Parameter Unknown Error Count: %d", send_parameter_result.default_error_count);
			    	exit(0);
			    }

			    if( ( send_parameter_result.success_count == 0) && (send_parameter_result.unmodified_count > 0 ) ) {
			        // no errors, all unmodified
			    } else {
                    send_device_reset();
                    rclcpp::sleep_for(3000ms);
			    }
			}

			// notice: calculated and cached params must take place after parameters are sent

			// calculated parameters, according to parameters from yaml
			PULSE_PER_REV = params_float[PARAM_GEAR_RATIO] * params_uint16[PARAM_ENCODER_PPR];
		    WHEEL_CIRCUMFERENCE = params_float[PARAM_WHEEL_DIA] * MATHPI;

		    TICKS_PER_METER = PULSE_PER_REV * (1.0f / WHEEL_CIRCUMFERENCE);
            RADIANS_PER_SECOND = ( ( 2.0f * MATHPI ) / (1.0f / params_uint8[PARAM_UPDATE_RATE])) / PULSE_PER_REV;

            LINEAR_OMEGA = (1.0f / WHEEL_CIRCUMFERENCE) * 2.0f * M_PI;
            ANGULAR_OMEGA = (params_float[PARAM_BASE_WIDTH] / (WHEEL_CIRCUMFERENCE * 2.0f)) * 2.0f * M_PI;

		    //LINEAR_RPM = (1.0f / WHEEL_CIRCUMFERENCE) * 60.0f;
            //ANGULAR_RPM = (params_float[PARAM_BASE_WIDTH] / (WHEEL_CIRCUMFERENCE * 2.0f)) * 60.0f;

		    COMMAND_TIMEOUT_SECS = ((double) params_uint8[PARAM_ALLOWED_SKIP]) / params_uint8[PARAM_UPDATE_RATE];
		    UPDATE_PERIOD = 1.0 / params_uint8[PARAM_UPDATE_RATE];
		    MONITOR_PERIOD = 1.0 / params_uint8[PARAM_MONITOR_RATE];

		    UPDATE_PERIOD_RTC_TICKS = 32768 / params_uint8[PARAM_UPDATE_RATE];
            UPDATE_PERIOD_RTC_TICKS_HALF = UPDATE_PERIOD_RTC_TICKS / 2;

		    // calculate boolean parameters for display
    		if(params_uint8[PARAM_CONFIG_FLAGS] & 0b00000001) { LEFT_REVERSE = true; } else { LEFT_REVERSE = false; }
    		if(params_uint8[PARAM_CONFIG_FLAGS] & 0b00000010) { RIGHT_REVERSE = true; } else { RIGHT_REVERSE = false; }
    		if(params_uint8[PARAM_CONFIG_FLAGS] & 0b00000100) { LEFT_SWAP = true; } else { LEFT_SWAP = false; }
    		if(params_uint8[PARAM_CONFIG_FLAGS] & 0b00001000) { RIGHT_SWAP = true; } else { RIGHT_SWAP = false; }
    		if(params_uint8[PARAM_CONFIG_FLAGS] & 0b00010000) { LEFT_ENC_AB = true; } else { LEFT_ENC_AB = false; }
    		if(params_uint8[PARAM_CONFIG_FLAGS] & 0b00100000) { RIGHT_ENC_AB = true; } else { RIGHT_ENC_AB = false; }
    		if(params_uint8[PARAM_CONFIG_FLAGS] & 0b01000000) { MODE1 = true; } else { MODE1 = false; }
    		if(params_uint8[PARAM_CONFIG_FLAGS] & 0b10000000) { MODE2 = true; } else { MODE2 = false; }

			// publishers
			if(pub_odometry) {
				odom_pub = this->create_publisher<nav_msgs::msg::Odometry>("/odom", rclcpp::QoS(QOS_HIST_DEPTH));
      		}

      		if(broadcast_tf2) {
      			tf_broadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
      		}

      		if(pub_joints) {
				joint_pub = this->create_publisher<sensor_msgs::msg::JointState>("/joint_states", rclcpp::QoS(QOS_HIST_DEPTH));
      		}

      		if(pub_diagnostics) {
				diag_pub = this->create_publisher<rosrider_interfaces::msg::Diagnostics>("/rosrider/diagnostics", rclcpp::QoS(QOS_HIST_DEPTH));
			}

      		// cmd_vel subscriber
      		cmd_sub = this->create_subscription<geometry_msgs::msg::Twist>(cmd_vel_topic, rclcpp::QoS(1), std::bind(&ROSRider::cmd_callback, this, _1));

			// main timer
			poll_period = NS_CONVERSION_CONSTANT / params_uint8[PARAM_UPDATE_RATE];
			poll_period_set = poll_period;
			timer_i2c = this->create_wall_timer(std::chrono::nanoseconds(poll_period), std::bind(&ROSRider::timer_i2c_callback, this));

			// poll lock: the driver follows the board, so the board must not follow the driver
			poll_lock = this->get_parameter("POLL_LOCK").as_bool();
			poll_lag_ms = this->get_parameter("POLL_LAG_MS").as_double();
			if(poll_lock && params_bool[PARAM_AUTO_SYNC]) {
				RCLCPP_ERROR(this->get_logger(), "POLL_LOCK needs AUTO_SYNC: False, poll lock is off");
				poll_lock = false;
			}
			if(!poll_lag_valid(poll_lag_ms)) {
				poll_lag_ms = std::clamp(poll_lag_ms, 0.0, POLL_LAG_MAX * poll_period / 1e6);
				RCLCPP_ERROR(this->get_logger(), "POLL_LAG_MS out of range, using %.1f", poll_lag_ms);
			}

		    auto param_change_callback = [this](std::vector<rclcpp::Parameter> parameters) {

		        auto result = rcl_interfaces::msg::SetParametersResult();
		        result.successful = true;

		        for(auto parameter : parameters) {

		            rclcpp::ParameterType parameter_type = parameter.get_type();

		            if(rclcpp::ParameterType::PARAMETER_NOT_SET == parameter_type) {
		          	    result.successful = false;
		            } else {

		                // poll lock params belong to the driver, they are not sent to the board
		                if(parameter.get_name() == "POLL_LOCK") {
		                    if(parameter.as_bool() && this->get_parameter("AUTO_SYNC").as_bool()) {
		                        result.successful = false;
		                        result.reason = "POLL_LOCK needs AUTO_SYNC: False";
		                    } else {
		                        poll_lock = parameter.as_bool();
		                        reset_poll_lock();
		                    }
		                    continue;
		                }

		                if(parameter.get_name() == "POLL_LAG_MS") {
		                    if(poll_lag_valid(parameter.as_double())) {
		                        poll_lag_ms = parameter.as_double();
		                    } else {
		                        result.successful = false;
		                        result.reason = "POLL_LAG_MS out of range";
		                    }
		                    continue;
		                }

		                if(parameter.get_name() == "AUTO_SYNC" && parameter.as_bool() && poll_lock) {
		                    result.successful = false;
		                    result.reason = "AUTO_SYNC needs POLL_LOCK: False";
		                    continue;
		                }

		                const ParamMetadata* metadata_ptr = get_param_metadata(parameter.get_name());

                        if(metadata_ptr) {

                            uint8_t send_result = 0;
                            ParamMetadata p = *metadata_ptr;

                            switch (p.c_type) {

                                case CParamDataType::C_TYPE_UINT8:
                                    send_result = send_uint8_param(p.param_index, parameter.as_int());
                                    break;

                                case CParamDataType::C_TYPE_UINT16:
                                    send_result = send_uint16_param(p.param_index, parameter.as_int());
                                    break;

                                case CParamDataType::C_TYPE_UINT32:
                                    send_result = send_uint32_param(p.param_index, parameter.as_int());
                                    break;

                                case CParamDataType::C_TYPE_INT16:
                                    send_result = send_int16_param(p.param_index, parameter.as_int());
                                    break;

                                case CParamDataType::C_TYPE_FLOAT:
                                    send_result = send_float_param(p.param_index, parameter.as_double());
                                    break;

                                case CParamDataType::C_TYPE_BOOL:
                                    send_result = send_bool_param(p.param_index, parameter.as_bool());
                                    break;

                                default:
                                    break;

                            }

                            if( send_result == UPDATE_SUCCESS ) {
                                result.successful &= true;
                                // BASE_WIDTH: the board only stores it (firmware 2026-12-12 on: no
                                // reboot request; an older board asks for one, handled where the status
                                // is read: board reset, odometry goes on). In PID mode the board does not
                                // use it: this node does, in odometry and for the twist -> wheel targets,
                                // so its own copy takes the new value at once. Change it standing.
                                if( parameter.get_name() == "BASE_WIDTH" ) {
                                    params_float[PARAM_BASE_WIDTH] = (float) parameter.as_double();
                                    ANGULAR_OMEGA = (params_float[PARAM_BASE_WIDTH] / (WHEEL_CIRCUMFERENCE * 2.0f)) * 2.0f * M_PI;
                                    RCLCPP_INFO(this->get_logger(), "BASE_WIDTH %.4f: odometry and turns use it now "
                                                "(to keep it: param yaml)", params_float[PARAM_BASE_WIDTH]);
                                }
                            } else {
                                RCLCPP_ERROR(this->get_logger(),
                                             "Failed Parameter Change Callback: '%s', error code: %d. indices: param_index=%d",
                                             parameter.get_name().c_str(),
                                             send_result,
                                             p.param_index);
                                result.successful = false;
                            }
                        } // metadata found
		            } // param type set
		        } // for loop end

		        return result;

		    };

		    callback_handler = this->add_on_set_parameters_callback(param_change_callback);

			RCLCPP_INFO(this->get_logger(), "ROSRider node started");

		}

	private:

		    int fd;
		    int rv;
		uint8_t read_state = 0;

		   bool i2c_enabled;
		   bool broadcast_tf2;
		   bool pub_odometry;
		   bool pub_joints;
		   bool pub_diagnostics;
		   bool debug_mode;
		uint8_t ros2rpi_config;

	   unsigned char override_buffer[8] = {0};
	   unsigned char param_result_buffer[4] = {0};

	   unsigned char status_buffer[32] = {0};

	   uint32_t encoder_left;
	   uint32_t encoder_right; 
	   
	     int8_t enc_dir_left;
	     int8_t enc_dir_right;

	    int16_t phase_error;
	    uint8_t packet_seq;
	    int16_t last_good_seq = -1;     // seq of the last packet that passed the checksum, -1 = none yet
	    int16_t last_good_phase = 0;    // its phase error, in rtc ticks
	    uint32_t bad_polls = 0;         // polls lost since then, to a failed read or a bad checksum

	    bool poll_lock;                 // shift our poll to follow the board's update
	    double poll_lag_ms;             // how long after the board's update to poll
	    int64_t poll_period;            // nominal poll period, ns
	    int64_t poll_period_set;        // period the timer has now, ns
	    double poll_drift = 0.0;        // learned clock drift, ns per poll
	    bool poll_locked = false;
	    int poll_lock_count = 0;        // polls in a row that disagree with poll_locked
	    uint8_t packet_checksum;

	    std::string odom_frame_id;
	    std::string base_frame_id;
	    std::string cmd_vel_topic;
	    
	    uint8_t prev_SYS_STATUS;
		uint8_t prev_PWR_STATUS;
		uint8_t prev_MTR_STATUS;

		rclcpp::Time current_time;
		std::chrono::steady_clock::time_point last_good_time;   // when last_good_seq was read
		rclcpp::Time corrected_time;
		rclcpp::Time prev_corrected_time;

		uint32_t i2c_read_status_error_count; 
		uint32_t i2c_read_status_checksum_error_count;

		string sys_status_str = "";
		string power_status_str = "";
		string motor_status_str = "";

		bool sensor_restart_required = false;

		void timer_i2c_callback() {

			current_time = rclcpp::Clock().now();

			// how late this poll woke up: timer's schedule against now
			double late_ms = (poll_period_set - timer_i2c->time_until_trigger().count()) / 1e6;

			// coast on the learned drift, a good packet corrects it below
			if(poll_lock) { set_poll_period(poll_period + poll_drift); }

			auto read_start = std::chrono::steady_clock::now();
			uint8_t rs = read_status(fd);
			double read_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - read_start).count();

			if(rs != 0) { 
				i2c_read_status_error_count++; 
				RCLCPP_INFO(this->get_logger(), "Read Error: %s, late %.2f ms, read %.2f ms", strerror(rs), late_ms, read_ms);
				if(i2c_read_status_error_count > MAX_I2C_READ_FAIL) { 
					RCLCPP_INFO(this->get_logger(), "read_status_error threshold exceeded");
					exit(0);
				}
				// status_buffer still holds the previous packet: do not process it again
				bad_polls++;
				return;
			} else { 
				i2c_read_status_error_count = 0; 
			}

			packet_seq = status_buffer[28];								                // seq: included in checksum
			phase_error = ( status_buffer[29] << 8 ) | status_buffer[30];	            // age: not included in checksum
			packet_checksum = status_buffer[31];						                // checksum itself

			if( phase_error > UPDATE_PERIOD_RTC_TICKS_HALF ) {                           // b. calculate phase error
                phase_error -= UPDATE_PERIOD_RTC_TICKS;
            } else if ( phase_error < -UPDATE_PERIOD_RTC_TICKS_HALF ) {
                phase_error += UPDATE_PERIOD_RTC_TICKS;
            }
			
			// the board let go of the bus before the end of the packet: the rest reads FF, seq, age and
			// checksum too. One in 256 of these passes the checksum, with a status byte of FF
			bool ff_tail = packet_seq == 0xFF && status_buffer[29] == 0xFF && status_buffer[30] == 0xFF && packet_checksum == 0xFF;

			if(!ff_tail && crc8ccitt(status_buffer, 29) == packet_checksum) {

				i2c_read_status_checksum_error_count = 0;

				last_good_phase = phase_error;

				if(poll_lock) { update_poll_lock(late_ms); }

				// steps since the last good packet. uint8_t arithmetic, so 255 -> 0 is one step.
				// 0 = no good packet yet, or the same packet again
				int seq_steps = (last_good_seq < 0) ? 0 : (uint8_t) (packet_seq - (uint8_t) last_good_seq);

				if(last_good_seq >= 0 && seq_steps == 0) {

					// skip if same packet
					RCLCPP_INFO(this->get_logger(), "Repeat SEQ: %d, SKIP", packet_seq);

					read_state = STATUS_SEQ_REPEAT;
					return;

				} else if(seq_steps > (int) bad_polls + 1) {

					// more steps than the polls we know we lost: continue with warning
					RCLCPP_INFO(this->get_logger(), "Jumped SEQ: %d, Prev: %d", packet_seq, last_good_seq);
					read_state = STATUS_SEQ_JUMP;

				} else {
					read_state = STATUS_OK;
				}

				bad_polls = 0;

				// first calculate odometry
				encoder_left = status_buffer[3] + (status_buffer[2] << 8) + (status_buffer[1] << 16) + (status_buffer[0] << 24);
				encoder_right = status_buffer[7] + (status_buffer[6] << 8) + (status_buffer[5] << 16) + (status_buffer[4] << 24);

				// get encoder directions
				enc_dir_left = (status_buffer[24] & 0x0F) - 1;
	            enc_dir_right = ((status_buffer[24] & 0xF0) >> 4) - 1;

				// velocity time base: the board's own update period, times the updates since the last
				// good packet. The encoder counts are cumulative, so a lost packet's travel is in this
				// delta. The Pi's read interval jitters on a busy Pi (reads bunch up a few ms apart)
				// and made the /odom speed spike: our clock only says about how many updates it was, as
				// seq wraps at 256. If the two disagree the board has restarted, and its counts with it.
				int updates = 0;        // 0 = cannot tell: first packet, or the board restarted
				if(last_good_seq >= 0) {
					long expected = std::lround(std::chrono::duration<double>(read_start - last_good_time).count() / UPDATE_PERIOD);
					int8_t off = (int8_t) (uint8_t) (seq_steps - expected);
					if(abs(off) <= SEQ_TIME_TOLERANCE && expected + off >= 1) {
						updates = expected + off;
					} else {
						RCLCPP_INFO(this->get_logger(), "Board restarted? seq %d after %d, expected %ld steps: odometry continues from here", packet_seq, last_good_seq, expected);
					}
				}

				if(updates > 0) {
					update_left_wheel(encoder_left);
					update_right_wheel(encoder_right);
				} else {
					// new starting point, not travel
					set_wheels(encoder_left, encoder_right);
				}

				double delta_seconds = updates * UPDATE_PERIOD;
				last_good_seq = packet_seq;
				last_good_time = read_start;

				update_pose(delta_seconds);
	            quaternion_from_euler(0, 0, pose_theta);      

	            // this is derived over packet age
				// with poll lock a late poll can be past half a period, where the phase error wraps
				// negative: the packet is that old, it is not from the future
				int packet_age = phase_error;
				if(poll_lock && packet_age < 0) { packet_age += UPDATE_PERIOD_RTC_TICKS; }

				rclcpp::Duration time_correction = rclcpp::Duration(0, ( ( packet_age / 32768.0 ) * NS_CONVERSION_CONSTANT ) );

				// this value will be used for stamping
				corrected_time = current_time - time_correction;

				// if timeskip use most recent time
				if(corrected_time < prev_corrected_time) {
					RCLCPP_INFO(this->get_logger(), "TIMESKIP detected");
					read_state = STATUS_TIMESKIP;
					corrected_time = current_time;
				}

				// record previous correction time
				prev_corrected_time = corrected_time;

				prev_SYS_STATUS = SYS_STATUS;
				prev_PWR_STATUS = PWR_STATUS;
				prev_MTR_STATUS = MTR_STATUS;

	            SYS_STATUS = status_buffer[27];
	            PWR_STATUS = status_buffer[25];
	            MTR_STATUS = status_buffer[26];

	            if(SYS_STATUS != prev_SYS_STATUS) {
	            	print_sys_status(this->get_logger(), SYS_STATUS);
	            	if(SYS_STATUS & 0x40) { 
					    send_device_reset();
					    rclcpp::sleep_for(1000ms);
					    last_good_seq = -1;     // its counts start over
	            	}
	            }

	            if(PWR_STATUS != prev_PWR_STATUS) {
	            	print_pwr_status(this->get_logger(), PWR_STATUS);
	            	// timeout
	            	if( PWR_STATUS & 0b10000000 ) {
	            	    target_left = 0.0f;
	            	    target_right = 0.0f;
	            	}
	            }

	            if(MTR_STATUS != prev_MTR_STATUS) {
	            	print_mtr_status(this->get_logger(), MTR_STATUS);
	            }

				if(pub_odometry) {

					auto odom_data = nav_msgs::msg::Odometry();

					odom_data.header.stamp = corrected_time;
		            odom_data.header.frame_id = odom_frame_id;
		            odom_data.child_frame_id = base_frame_id;
		            odom_data.pose.pose.position.x = pose_x;
		            odom_data.pose.pose.position.y = pose_y;

		            // fill in pose
		            odom_data.pose.pose.orientation.x = orientation[0];
		            odom_data.pose.pose.orientation.y = orientation[1];
		            odom_data.pose.pose.orientation.z = orientation[2];
		            odom_data.pose.pose.orientation.w = orientation[3];

		            // twist
		            odom_data.twist.twist.linear.x = pose_xVel;
		            odom_data.twist.twist.angular.z = pose_thetaVel;

		            // covariances
                    odom_data.pose.covariance[0] = 0.01;
                    odom_data.pose.covariance[7] = 0.01;
                    odom_data.pose.covariance[35] = 0.01;

                    odom_data.twist.covariance[0] = 0.01;
                    odom_data.twist.covariance[7] = 0.00001;
                    odom_data.twist.covariance[35] = 0.05;

		            odom_pub->publish(odom_data);

				}

				if(broadcast_tf2) {

					auto transform = geometry_msgs::msg::TransformStamped();

					transform.header.stamp = corrected_time;
		            transform.header.frame_id = odom_frame_id;
		            transform.child_frame_id = base_frame_id;
		            transform.transform.translation.x = pose_x;
		            transform.transform.translation.y = pose_y;
		            transform.transform.translation.z = 0.0;
		            transform.transform.rotation.x = orientation[0];
		            transform.transform.rotation.y = orientation[1];
		            transform.transform.rotation.z = orientation[2];
		            transform.transform.rotation.w = orientation[3];

		            tf_broadcaster->sendTransform(transform);

				}

				if(pub_joints) {

					auto joint_states = sensor_msgs::msg::JointState();

					float left_wheel_position = ((encoder_left % PULSE_PER_REV) / (PULSE_PER_REV * 1.0f)) * 2.0f * MATHPI;
		            float right_wheel_position = ((encoder_right % PULSE_PER_REV) / (PULSE_PER_REV * 1.0f)) * 2.0f * MATHPI;
		       
		            joint_states.header.stamp = corrected_time;
		            joint_states.name = { "wheel_left_joint", "wheel_right_joint" };
		            joint_states.position = { left_wheel_position, right_wheel_position };

		            joint_pub->publish(joint_states);
				}

				if(pub_diagnostics) {

					auto diag_message = rosrider_interfaces::msg::Diagnostics();

					diag_message.phase_error = phase_error;

					diag_message.bus_current = (status_buffer[9] + (status_buffer[8] << 8)) / 10000.0;     // amps
		            diag_message.bus_voltage = (status_buffer[11] + (status_buffer[10] << 8)) / 1000.0;

                    cs_left_scaled = (int16_t) (status_buffer[13] + (status_buffer[12] << 8));
                    cs_right_scaled = (int16_t) (status_buffer[15] + (status_buffer[14] << 8));

                    // CURRENT_CONVERSION_UNSCALER = 6.6f / 32767.0f
		       		diag_message.cs_left =  cs_left_scaled * CURRENT_CONVERSION_UNSCALER;
		            diag_message.cs_right = cs_right_scaled * CURRENT_CONVERSION_UNSCALER;

					diag_message.pwm_left = status_buffer[17] + (status_buffer[16] << 8);
					diag_message.pwm_right = status_buffer[19] + (status_buffer[18] << 8);

		            // current RPM RAW values, multiply by RADIANS_PER_SECOND and apply sign by encoder_dir
		            if(enc_dir_left == -1) {
		                diag_message.omega_left = -((status_buffer[20] << 8 | status_buffer[21]) * RADIANS_PER_SECOND);
		            } else {
		                diag_message.omega_left = (status_buffer[20] << 8 | status_buffer[21]) * RADIANS_PER_SECOND;
		            }
		            if(enc_dir_right == -1) {
		                diag_message.omega_right = -((status_buffer[22] << 8 | status_buffer[23]) * RADIANS_PER_SECOND);
		            } else {
		                diag_message.omega_right = (status_buffer[22] << 8 | status_buffer[23]) * RADIANS_PER_SECOND;
		            }

		            diag_message.target_left = target_left;
		            diag_message.target_right = target_right;

		            diag_message.system_status = SYS_STATUS;
					diag_message.power_status = PWR_STATUS;
		            diag_message.motor_status = MTR_STATUS;

		            diag_pub->publish(diag_message);

				}
 
			} else {
				i2c_read_status_checksum_error_count++;
				read_state = STATUS_CHECKSUM_ERROR;
				bad_polls++;
				log_bad_packet(late_ms, read_ms);
			}

			if(i2c_read_status_checksum_error_count > MAX_I2C_CHECKSUM_FAIL) {
				RCLCPP_INFO(this->get_logger(), "read_status_checksum_error threshold exceeded");
				exit(0);
			}

		}

		// POLL LOCK
		// The board free runs (AUTO_SYNC: False) and reports how long ago it updated, in the phase
		// error. We shift our own timer so each poll lands POLL_LAG_MS after the update: far from
		// the update itself, where a read gets half of the old packet and half of the new one.
		// Our own late wake-up is taken out first, so a busy Pi does not push the phase around.

		bool poll_lag_valid(double lag_ms) const {
			return lag_ms >= 0.0 && lag_ms <= POLL_LAG_MAX * poll_period / 1e6;
		}

		// the timer keeps its grid: the new period counts from the next scheduled poll
		void set_poll_period(int64_t period) {
			int64_t old_period;
			if(rcl_timer_exchange_period(timer_i2c->get_timer_handle().get(), period, &old_period) == RCL_RET_OK) {
				poll_period_set = period;
			}
		}

		void reset_poll_lock() {
			poll_drift = 0.0;
			poll_locked = false;
			poll_lock_count = 0;
			set_poll_period(poll_period);
		}

		// call with a good packet only
		void update_poll_lock(double late_ms) {

			// how far from the lag we want, ns. positive: we poll too late. shortest way around
			double error = (phase_error / 32768.0) * NS_CONVERSION_CONSTANT - (late_ms + poll_lag_ms) * 1e6;
			error = std::remainder(error, (double) poll_period);

			bool near = fabs(error) < POLL_LOCK_NEAR * poll_period;

			if(near) {
				double drift_limit = POLL_LOCK_DRIFT * poll_period;
				poll_drift = std::clamp(poll_drift - POLL_LOCK_KI * error, -drift_limit, drift_limit);
			}

			double slew_limit = POLL_LOCK_SLEW * poll_period;
			double correction = std::clamp(-POLL_LOCK_KP * error, -slew_limit, slew_limit);
			set_poll_period(poll_period + poll_drift + correction);

			if(near == poll_locked) {
				poll_lock_count = 0;
			} else if(++poll_lock_count >= POLL_LOCK_COUNT) {
				poll_locked = near;
				poll_lock_count = 0;
				RCLCPP_INFO(this->get_logger(), "Poll lock %s, phase %d, %.2f ms off", poll_locked ? "LOCKED" : "LOST", phase_error, error / 1e6);
			}
		}

		// a packet that failed the checksum: its phase against the last good packet's, how late the
		// poll woke up, how long the read took, and the raw bytes (28 seq, 29-30 phase, 31 checksum)
		void log_bad_packet(double late_ms, double read_ms) const {

			char hex[sizeof(status_buffer) * 3 + 1];
			for(size_t i = 0; i < sizeof(status_buffer); i++) { snprintf(hex + i * 3, 4, "%02X ", status_buffer[i]); }
			hex[sizeof(status_buffer) * 3 - 1] = 0;

			RCLCPP_INFO(this->get_logger(), "Checksum Error, Packet Seq: %d, last good: %d, phase %d (last good %d), late %.2f ms, read %.2f ms [%s]",
			            packet_seq, last_good_seq, phase_error, last_good_phase, late_ms, read_ms, hex);
		}

	    void cmd_callback(const geometry_msgs::msg::Twist t) const {

		    // calculate PID targets
		    // target_left = ((t.linear.x * LINEAR_RPM) - (t.angular.z * ANGULAR_RPM));
		    // target_right = ((t.linear.x * LINEAR_RPM) + (t.angular.z * ANGULAR_RPM));

		    // Notice: Documentation
		    // LINEAR_OMEGA = (1.0f / WHEEL_CIRCUMFERENCE) * 2.0f * M_PI;
            // ANGULAR_OMEGA = (params_float[PARAM_BASE_WIDTH] / (WHEEL_CIRCUMFERENCE * 2.0f)) * 2.0f * M_PI;

		    target_left = ((t.linear.x * LINEAR_OMEGA) - (t.angular.z * ANGULAR_OMEGA));
		    target_right = ((t.linear.x * LINEAR_OMEGA) + (t.angular.z * ANGULAR_OMEGA));

	   		unsigned char pid_target_buffer[8] = {0};

			f.f32 = target_left;
			pid_target_buffer[0] = f.ui8[0];
			pid_target_buffer[1] = f.ui8[1];
			pid_target_buffer[2] = f.ui8[2];
			pid_target_buffer[3] = f.ui8[3];

			f.f32 = target_right;
			pid_target_buffer[4] = f.ui8[0];
			pid_target_buffer[5] = f.ui8[1];
			pid_target_buffer[6] = f.ui8[2];
			pid_target_buffer[7] = f.ui8[3];

			uint8_t rw = I2C_RW_Block(fd, 0x02, I2C_SMBUS_WRITE, 8, pid_target_buffer);
			i2c_default_error_handler(rw);

	    }

		uint8_t read_status(int fd) {
			return I2C_RW_Block(fd, 0xA0, I2C_SMBUS_READ, 32, status_buffer);
		}

		uint8_t send_sysctl(int fd, uint8_t command) {

			unsigned char sysctl_buffer[4] = {0};
			sysctl_buffer[3] = command;

			uint8_t rw = I2C_RW_Block(fd, 0x04, I2C_SMBUS_WRITE, 4, sysctl_buffer);
		    return i2c_default_error_handler(rw);

		}

		uint8_t i2c_default_error_handler(uint8_t rw) const {
			if(rw == 0) { return 0; } else {
				RCLCPP_INFO(this->get_logger(), "I2C Error: %s", strerror(rw));
				return rw;
			}
		}

		uint8_t update_parameter(int fd, uint8_t address) {
            // write parameter
			uint8_t rw = I2C_RW_Block(fd, address, I2C_SMBUS_WRITE, 8, override_buffer);
			rclcpp::sleep_for(1ms);
		    return rw;
		}

		uint8_t read_parameter_result(int fd) {
            // read result
		    uint8_t rd = I2C_RW_Block(fd, 0xB0, I2C_SMBUS_READ, 4, param_result_buffer);
		    rclcpp::sleep_for(1ms);
		    return rd;
		}

		// packet: [index, 0, 0, D1, D2, D3, D3, CHECKSUM]

		uint8_t send_uint8_param(uint8_t param_index, uint8_t p_uint8) {

		    memset(override_buffer, 0, sizeof(override_buffer));

			override_buffer[0] = param_index;                                               // first byte is param_index
			override_buffer[1] = 0;
			override_buffer[2] = 0;

			override_buffer[3] = p_uint8;                                                   // we put uint8 value in buffer[3]
			override_buffer[7] = crc8ccitt(override_buffer, 7);			                    // calculate crc

			uint8_t RW = update_parameter(fd, EEPROM_WRITE_UINT8);                          // update parameter

			if( RW == 0 ) {
			    uint8_t RD = read_parameter_result(fd);
			    if( RD == 0 ) { return param_result_buffer[3]; } else { return RD; }
			} else { return RW; }

		}

		uint8_t send_uint16_param(uint8_t param_index, uint16_t p_uint16) {

		    memset(override_buffer, 0, sizeof(override_buffer));

			override_buffer[0] = param_index;                                               // first byte is param_index
			override_buffer[1] = 0;
			override_buffer[2] = 0;

            override_buffer[3] = (uint8_t) (p_uint16 & 0xFF);                               // LSB
            override_buffer[4] = (uint8_t) ((p_uint16 >> 8) & 0xFF);                        // MSB
			override_buffer[7] = crc8ccitt(override_buffer, 7);                             // calculate crc

			uint8_t RW = update_parameter(fd, EEPROM_WRITE_UINT16);

			if( RW == 0 ) {
			    uint8_t RD = read_parameter_result(fd);
			    if( RD == 0 ) { return param_result_buffer[3]; } else { return RD; }
			} else { return RW; }

		}

		uint8_t send_uint32_param(uint8_t param_index, uint32_t p_uint32) {

		    memset(override_buffer, 0, sizeof(override_buffer));

			override_buffer[0] = param_index;                                               // first byte is param_index
			override_buffer[1] = 0;
			override_buffer[2] = 0;

            override_buffer[3] = (uint8_t) (p_uint32 & 0xFF);                               // LSB
            override_buffer[4] = (uint8_t) ((p_uint32 >> 8) & 0xFF);
            override_buffer[5] = (uint8_t) ((p_uint32 >> 16) & 0xFF);
            override_buffer[6] = (uint8_t) ((p_uint32 >> 24) & 0xFF);                       // MSB
			override_buffer[7] = crc8ccitt(override_buffer, 7);                             // calculate crc

			uint8_t RW = update_parameter(fd, EEPROM_WRITE_UINT32);

			if( RW == 0 ) {
			    uint8_t RD = read_parameter_result(fd);
			    if( RD == 0 ) { return param_result_buffer[3]; } else { return RD; }
			} else { return RW; }

		}

		uint8_t send_int16_param(uint8_t param_index, int16_t p_int16) {

		    memset(override_buffer, 0, sizeof(override_buffer));

			override_buffer[0] = param_index;                                               // first byte is param_index
			override_buffer[1] = 0;
			override_buffer[2] = 0;

            override_buffer[3] = (uint8_t) (p_int16 & 0xFF);                                // LSB
            override_buffer[4] = (uint8_t) ((p_int16 >> 8) & 0xFF);                         // MSB
			override_buffer[7] = crc8ccitt(override_buffer, 7);                             // calculate crc

			uint8_t RW = update_parameter(fd, EEPROM_WRITE_INT16);

			if( RW == 0 ) {
			    uint8_t RD = read_parameter_result(fd);
			    if( RD == 0 ) { return param_result_buffer[3]; } else { return RD; }
			} else { return RW; }

		}

		uint8_t send_float_param(uint8_t param_index, double p_float) {

		    memset(override_buffer, 0, sizeof(override_buffer));

			override_buffer[0] = param_index;                                               // first byte is param_index
			override_buffer[1] = 0;
			override_buffer[2] = 0;

			f.f32 = (float) p_float;                                                        // next four bytes are float
			override_buffer[3] = f.ui8[0];
			override_buffer[4] = f.ui8[1];
			override_buffer[5] = f.ui8[2];
			override_buffer[6] = f.ui8[3];
			override_buffer[7] = crc8ccitt(override_buffer, 7);                             // calculate crc

			uint8_t RW = update_parameter(fd, EEPROM_WRITE_FLOAT);

			if( RW == 0 ) {
			    uint8_t RD = read_parameter_result(fd);
			    if( RD == 0 ) { return param_result_buffer[3]; } else { return RD; }
			} else { return RW; }

		}

		uint8_t send_bool_param(uint8_t param_index, bool p_bool) {

		    memset(override_buffer, 0, sizeof(override_buffer));

			override_buffer[0] = param_index;                                               // first byte is param_index
			override_buffer[1] = 0;
			override_buffer[2] = 0;

			override_buffer[3] = (p_bool ? 1 : 0);                                          // bool value
			override_buffer[7] = crc8ccitt(override_buffer, 7);                             // calculate crc

			uint8_t RW = update_parameter(fd, EEPROM_WRITE_BOOL);

			if( RW == 0 ) {
			    uint8_t RD = read_parameter_result(fd);
			    if( RD == 0 ) { return param_result_buffer[3]; } else { return RD; }
			} else { return RW; }

		}

	    void process_parameter_result(ParameterResult &cumulative_result,
	                                  uint8_t send_result,
	                                  uint8_t index,
	                                  const char *names[],
	                                  const char *value) {

	        switch(send_result) {

                case UPDATE_SUCCESS:
                    RCLCPP_INFO(this->get_logger(), "%s: %s, UPDATE_SUCCESS", names[index], value);
                    cumulative_result.success_count++;
                    break;

                case UPDATE_UNCHANGED:
                    // RCLCPP_INFO(this->get_logger(), "%s: %s, UPDATE_UNCHANGED", names[index], value);
                    cumulative_result.unmodified_count++;
                    break;

                case UPDATE_WR_ERROR:
                    RCLCPP_INFO(this->get_logger(), "%s: %s, UPDATE_WR_ERROR", names[index], value);
                    cumulative_result.write_error_count++;
                    break;

                case UPDATE_CHECKSUM:
                    RCLCPP_ERROR(this->get_logger(), "%s: %s, UPDATE_CHECKSUM", names[index], value);
                    cumulative_result.checksum_error_count++;
                    break;

                case UPDATE_DENIED:
                    RCLCPP_INFO(this->get_logger(), "%s: %s, UPDATE_DENIED", names[index], value);
                    cumulative_result.override_denied++;
                    break;

                case UPDATE_FP_ERROR:
                    RCLCPP_INFO(this->get_logger(), "%s: %s, UPDATE_FP_ERROR", names[index], value);
                    cumulative_result.override_fp_error++;
                    break;

                case UPDATE_MOD_STATE:
                    RCLCPP_INFO(this->get_logger(), "%s: %s, UPDATE_MOD_STATE", names[index], value);
                    cumulative_result.override_count++;
                    break;

                default:
                    RCLCPP_ERROR(this->get_logger(), "%s: %s, Parameter i2c_write_result[3]: %d", names[index], value, send_result);
                    cumulative_result.default_error_count++;
                    break;

	        }
	    }



        // { param_index, 0, 0, MSB1, MSB2, MSB3, MSB4, checksum }
		ParameterResult send_parameters() {

		    ParameterResult cumulative_result;

			// send uint8 parameters
			for(uint8_t param_index = 0; param_index < SIZE_PARAMS_UINT8; param_index++) {
			    if(param_index == PARAM_I2C_ADDRESS) {      // do not sent i2c address as standard parameter
			        continue;
			    }
				uint8_t temp_uint8 = this->get_parameter(names_uint8[param_index]).as_int();
			    uint8_t parameter_result = send_uint8_param(param_index, temp_uint8);
			    process_parameter_result(cumulative_result, parameter_result, param_index, names_uint8, std::to_string(temp_uint8).c_str());
			    rclcpp::sleep_for(10ms);
			}

			// send uint16 parameters
			for(uint8_t param_index = 0; param_index < SIZE_PARAMS_UINT16; param_index++) {
				uint16_t temp_uint16 = this->get_parameter(names_uint16[param_index]).as_int();
                uint8_t parameter_result = send_uint16_param(param_index, temp_uint16);
                process_parameter_result(cumulative_result, parameter_result, param_index, names_uint16, std::to_string(temp_uint16).c_str());
                rclcpp::sleep_for(10ms);
			}

			// send uint32 parameters
			for(uint8_t param_index = 0; param_index < SIZE_PARAMS_UINT32; param_index++) {
				uint32_t temp_uint32 = this->get_parameter(names_uint32[param_index]).as_int();
                uint8_t parameter_result = send_uint32_param(param_index, temp_uint32);
                process_parameter_result(cumulative_result, parameter_result, param_index, names_uint32, std::to_string(temp_uint32).c_str());
                rclcpp::sleep_for(10ms);
			}

			// send int16 parameters
			for(uint8_t param_index = 0; param_index < SIZE_PARAMS_INT16; param_index++) {
				int16_t temp_int16 = this->get_parameter(names_int16[param_index]).as_int();
                uint8_t parameter_result = send_int16_param(param_index, temp_int16);
                process_parameter_result(cumulative_result, parameter_result, param_index, names_int16, std::to_string(temp_int16).c_str());
                rclcpp::sleep_for(10ms);
			}

			// send float parameters
			for(uint8_t param_index = 0; param_index < SIZE_PARAMS_FLOAT; param_index++) {
				float temp_float = this->get_parameter(names_float[param_index]).as_double();
                uint8_t parameter_result = send_float_param(param_index, temp_float);
                process_parameter_result(cumulative_result, parameter_result, param_index, names_float, std::to_string(temp_float).c_str());
                rclcpp::sleep_for(10ms);
			}

			// send boolean parameters
			for(uint8_t param_index = 0; param_index < SIZE_PARAMS_BOOL; param_index++) {
				bool temp_bool = this->get_parameter(names_bool[param_index]).as_bool();
			    uint8_t parameter_result = send_bool_param(param_index, temp_bool);
				process_parameter_result(cumulative_result, parameter_result, param_index, names_bool, std::to_string(temp_bool).c_str());
				rclcpp::sleep_for(10ms);
			}

			return cumulative_result;
		}

	    uint8_t send_hat_command(int fd, uint8_t output) {

	    	int rv_hat = ioctl(fd, I2C_SLAVE, 0x20);
	    	if(rv_hat < 0) { return rv_hat; }

            unsigned char hat_command[1] = {0};

            // notice hat_command[0] is 0x0 at this point.
            int rw_hat = I2C_RW_Block(fd, 0x03, I2C_SMBUS_WRITE, 1, hat_command);

            hat_command[0] = output;
            rw_hat = I2C_RW_Block(fd, 0x01, I2C_SMBUS_WRITE, 1, hat_command);

            return rw_hat;
	    }

	    uint8_t send_posix_time(int fd) {

            int rv_sync = ioctl(fd, I2C_SLAVE, 0x3c);
            if(rv_sync < 0) { return rv_sync; }

            struct timeval tv;
            uint32_t posix_time;

            // precision Loop: wait for top of the second
            while(1) {
                gettimeofday(&tv, NULL);
                if (tv.tv_usec < 5) { // < 5 microseconds (0.5 is hard to hit in C userspace)
                    break;
                }
            }

            posix_time = (uint32_t) tv.tv_sec;

            // pack data (4 bytes time + 1 byte checksum)
            unsigned char send_array[5];

            // copy integer memory to byte array
            memcpy(send_array, &posix_time, 4);

            // calculate checksum on the first 4 bytes
            uint8_t checksum = crc8ccitt(send_array, 4);

            // append checksum to the end
            send_array[4] = checksum;

            // 5. Send Block
            // Register: 0x06 (setRTC)
            // Mode: WRITE
            // Length: 5 bytes
            int rw_rtc = I2C_RW_Block(fd, 0x06, I2C_SMBUS_WRITE, 5, send_array);
            if (rw_rtc >= 0) {
                char rtc_buffer[64];
                snprintf(rtc_buffer, sizeof(rtc_buffer), "%ld.%06ld", tv.tv_sec, tv.tv_usec);
                RCLCPP_INFO(this->get_logger(), "RTC POSIX: %s", rtc_buffer);
            }
            return rw_rtc;
        }

	    uint8_t send_device_reset(void) {
	    	RCLCPP_INFO(this->get_logger(), "Sending RESET");
	    	return send_sysctl(fd, 0x01);
	    }

		rclcpp::TimerBase::SharedPtr timer_i2c;
		rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub;
		rclcpp::Publisher<rosrider_interfaces::msg::Diagnostics>::SharedPtr diag_pub;
		rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub;
		rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub;
		std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster;
		OnSetParametersCallbackHandle::SharedPtr callback_handler;

};

int main(int argc, const char * argv[]) {
	rclcpp::init(argc, argv);
	rclcpp::spin(std::make_shared<ROSRider>());
	rclcpp::shutdown();
	return 0;
}

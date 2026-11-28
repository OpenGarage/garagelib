#include <cstdint>
#include <secplus.h>
#include <Arduino.h>
#include <SoftwareSerial.h>
#include "secplus1_receiver.h"
#include "secplus2_recovery.h"

//#define GARAGELIB_DEBUG
#ifdef GARAGELIB_DEBUG
#define GARAGELIB_PRINT_TAG Serial.print(F("[GARAGELIB] "))
#define GARAGELIB_PRINT(x) GARAGELIB_PRINT_TAG; Serial.print(x)
#define GARAGELIB_PRINTLN(x) GARAGELIB_PRINT_TAG; Serial.println(x)
#else
#define GARAGELIB_PRINT(x)
#define GARAGELIB_PRINTLN(x)
#endif

namespace SecPlusCommon {
	static const size_t metadata_size = 2;
	static SoftwareSerial *sw_serial = NULL;
	static void delete_sw_serial() {
		if(sw_serial != NULL) {
			sw_serial->end();
			delete sw_serial;
			sw_serial = NULL;
		}
	}
	#define NEW_COMMAND_BUFFER(NAME, PACKET, CAP) uint8_t NAME[(PACKET+SecPlusCommon::metadata_size)*CAP]

	enum class DoorStatus : uint8_t {
		UNKNOWN = 0,
		OPEN,
		CLOSED,
		STOPPED,
		OPENING,
		CLOSING,
	};

	class CommandBuffer {
		public:
			CommandBuffer(const size_t packet_size, const size_t buffer_capacity, uint8_t *buffer) {
				this->packet_size = packet_size + metadata_size;
				this->buffer_capacity = buffer_capacity;
				this->buffer = buffer;
			}

			uint8_t get_size() {
				return size;
			}

			uint8_t *get_head() {
				return buffer + (head_index * packet_size) + metadata_size;
			}

			uint16_t get_delay() {
				uint8_t *delay_b = (buffer + (head_index * packet_size));
				return (((uint16_t) *delay_b) << 8) | *(delay_b+1);
			}

			void pop() {
				head_index = (head_index + 1) % buffer_capacity;
				size -= 1;
			}

			void discard_tail() { --size; }

			uint8_t *push_next() {
				if (size == buffer_capacity) {
					return nullptr;
				} else {
					uint8_t next_index = (head_index + size) % buffer_capacity;
					uint8_t *b = buffer + (next_index * packet_size);
					size += 1;
					return b;
				}
			}
		private:
			uint8_t head_index = 0;
			uint8_t size = 0;
			uint8_t *buffer;

			uint8_t packet_size;
			size_t buffer_capacity;
	};
}

namespace SecPlus2 {
	enum class Command : uint16_t {
		UNKNOWN = 0x000,
		GET_STATUS = 0x080,
		STATUS = 0x081,
		OBST_1 = 0x084,
		OBST_2 = 0x085,
		BATTERY_STATUS = 0x09d,
		PAIR_3 = 0x0a0,
		PAIR_3_RESP = 0x0a1,
		LEARN = 0x181,
		LOCK = 0x18c,
		DOOR_ACTION = 0x280,
		LIGHT = 0x281,
		MOTOR_ON = 0x284,
		MOTION = 0x285,
		GET_PAIRED_DEVICES = 0x307,
		PAIRED_DEVICES = 0x308,
		CLEAR_PAIRED_DEVICES = 0x30D,
		LEARN_1 = 0x391,
		PING = 0x392,
		PING_RESP = 0x393,
		PAIR_2 = 0x400,
		PAIR_2_RESP = 0x401,
		SET_TTC = 0x402,
		CANCEL_TTC = 0x408,
		TTC = 0x40a,
		GET_OPENINGS = 0x48b,
		OPENINGS = 0x48c,
		MAX,
	};

	enum class DoorAction : uint8_t {
		CLOSE = 0,
		OPEN = 1,
		TOGGLE = 2,
		STOP = 3,
	};

	const size_t SEC2_PACKET_SIZE = 19;
	const size_t COMMAND_BUFFER_CAPACITY = 10;
	const uint32_t SEC2_PREAMBLE = 0x00550100;

	class SecPlusReader {
		public:
			SecPlusReader() {}

			uint8_t* get_packet() {
				return packet;
			}

			bool read_byte(uint8_t b) {
				if (index == 0) {
					// If scanning for the preamble shift the current result and add the new part
					preamble <<= 8;
					preamble |= b;
					preamble &= 0x00FFFFFF;

					// If preamble matches start to read rest of packet
					if (preamble == SEC2_PREAMBLE) {
						index = 3;
					}

					return false;
				} else {
					packet[index] = b;
					index += 1;

					// After reading packet reset and return true (ready to use)
					if (index == SEC2_PACKET_SIZE) {
						index = 0;
						preamble = 0;

						return true;
					} else {
						return false;
					}
				}
			}

		private:
			uint8_t packet[SEC2_PACKET_SIZE] = {0x55, 0x01, 0x00};
			uint8_t index = 0;
			uint32_t preamble = 0;
	};

	const size_t FAILED_COMMAND_DELAY = 100;
	const size_t SYNC_DELAY = 1000;

	typedef struct {
		SecPlusCommon::DoorStatus door_state;
		bool light_state;
		bool lock_state;
		bool obstruction_state;
		bool motor_state;
		bool button_state;
		bool battery_state;
		bool learn_state;
		uint16_t openings;
	} state_struct_t;

	typedef void (*state_callback_t)(state_struct_t state);

	class Garage {
		public:
			Garage(uint32_t client_id, int rx_pin, int tx_pin, bool check_collision = true) {
				this->client_id = client_id;
				this->check_collision = check_collision;
				this->rx_pin = rx_pin;
				this->tx_pin = tx_pin;
				this->reader = SecPlusReader();
			}

			// Identity may only change before this instance has started using the bus.
			bool set_client_id(uint32_t id) {
				if (started || buf.get_size() || !id) return false;
				client_id = id;
				return true;
			}

			bool set_rolling_code_source(bool (*source)(uint32_t &)) {
				if (started) return false;
				code_source = source;
				return true;
			}

			void begin() {
				if (!client_id) return;
				started = true; enabled=true;
				SecPlusCommon::delete_sw_serial();
				SecPlusCommon::sw_serial = new SoftwareSerial();
				// Start Serial with 8 bits no parity 1 stop bit and inverted
				SecPlusCommon::sw_serial->begin(9600, SWSERIAL_8N1, rx_pin, tx_pin, true);
				SecPlusCommon::sw_serial->enableIntTx(true);
			}

			void enable_callback(state_callback_t callback) {
				this->state_callback = callback;
			}

			int8_t request_status() {
				if (!client_id) return -1;
				ask_for_status=true; return 0;
			}

			int8_t request_openings() {
				if (!client_id) return -1;
				ask_for_openings=true; return 0;
			}

			int8_t set_lock(bool lock_status) {
				// Lock status should be the 1st and 2nd bits of data, 00 and 01 are off and on
				return queue_command(Command::LOCK, lock_status, 0, 100);
			}

			int8_t toggle_lock() {
				// Lock status should be the 1st and 2nd bits of data, 10 is toggle
				return queue_command(Command::LOCK, 0b10, 0, 100);
			}

			int8_t set_light(bool light_status) {
				// Light status should be the 1st and 2nd bits of data, 00 and 01 are off and on
				return queue_command(Command::LIGHT, light_status, 0, 100);
			}

			int8_t toggle_light() {
				// Light status should be the 1st and 2nd bits of data, 10 is toggle
				return queue_command(Command::LIGHT, 0b10, 0, 100);
			}

			int8_t set_door(DoorAction door_action) {
				// Door action is in the 1st and 2nd bits of data
				// Pressed bit is the 5th bit (1st bit of the high part) which needs to be high to work
				// (though other implementations send a high then a low)
				uint16 data_high = 0;

				// For now door id is 1
				uint16 door_id = 1;
				// Door id is the 12th and 13th bits (8th and 9st bits of the high part)
				data_high |= door_id << 8;

				// First send a pressed then a releaase
				int8_t err = queue_command(Command::DOOR_ACTION, static_cast<uint8_t>(door_action), data_high+1, 250);
				if (err < 0) return err;
				err=queue_command(Command::DOOR_ACTION, static_cast<uint8_t>(door_action), data_high, 40);
				if (err<0) while (buf.get_size()) buf.pop(); // never leave a press without its release
				return err;
			}

			int8_t open_door() {
				return set_door(DoorAction::OPEN);
			}

			int8_t close_door() {
				return set_door(DoorAction::CLOSE);
			}

			int8_t toggle_door() {
				return set_door(DoorAction::TOGGLE);
			}

			int8_t stop_door() {
				return set_door(DoorAction::STOP);
			}

			void loop() {
				if (!client_id || !enabled || !SecPlusCommon::sw_serial) return;
				// Bounded RX service even when controls have faulted.
				for (unsigned n=0;n<64 && SecPlusCommon::sw_serial->available();++n) {
					const int byte=SecPlusCommon::sw_serial->read();
					if (byte>=0 && reader.read_byte(uint8_t(byte))) process_packet(reader.get_packet());
				}
				const uint32_t now=millis();
				const auto previous_phase=recovery.phase;
				recovery.tick(now);
				if (recovery.phase!=previous_phase) {
					query_cached=false;
					// The seek's first query may be ignored while the opener resyncs our
					// rolling code; refresh openings after synchronized status observation.
					if (recovery.phase==SecPlus2Recovery::Session::Phase::OBSERVED) ask_for_openings=true;
				}
				if (!recovery.fresh(now) && state.door_state!=SecPlusCommon::DoorStatus::UNKNOWN) {
					state.door_state=SecPlusCommon::DoorStatus::UNKNOWN; update_callback();
				}
				if (ask_for_status) { recovery.request_status(now); ask_for_status=false; }
				if (buf.get_size() && !release_pending &&
				    (!recovery.ready(now) || uint32_t(now-queued_ms)>=2000)) {
					while (buf.get_size()) buf.pop(); ++expired_commands;
				}
				if (SecPlusCommon::sw_serial->available() && !(release_pending && uint32_t(now-pressed_ms)>=1000)) return;
				if ((int32_t)(now-next_command_time)<0) return;
				if (buf.get_size()) {
					uint32_t rc,data; uint64_t fixed;
					if (decode_wireline(buf.get_head(),&rc,&fixed,&data)<0) {
						// A corrupt queued release cannot be sent or retried. Keep controls
						// faulted, but do not leave release_pending blocking status queries.
						control_fault=true; release_pending=false; buf.pop(); return;
					}
					const auto cmd=static_cast<Command>(((fixed>>24)&0xf00)|(data&0xff));
					const bool door=cmd==Command::DOOR_ACTION;
					const bool press=door && (data & 0x10000);
					const bool overdue=release_pending && uint32_t(now-pressed_ms)>=1000;
					const int8_t result=send_data(buf.get_head(),overdue);
					if (result==-1) { ++tx_deferrals; next_command_time=now+100; return; }
					if (result==-2) { control_fault=true; ++write_failures; }
					// Local optimistic bookkeeping is distinct from received self echoes.
					if (result==0) process_packet(buf.get_head(),false);
					next_command_time=now+buf.get_delay(); buf.pop();
					if (press) { release_pending=true; pressed_ms=now; }
					else if (door) release_pending=false;
					return; // no second UART write in this service
				}
				if (release_pending) { control_fault=true; return; }
				const auto due=recovery.due(now);
				if (due==SecPlus2Recovery::Query::NONE && !(ask_for_openings && recovery.ready(now))) return;
				if (!query_cached) {
					const Command cmd=due==SecPlus2Recovery::Query::OPENINGS || due==SecPlus2Recovery::Query::NONE ?
					    Command::GET_OPENINGS : Command::GET_STATUS;
					query_is_extra=due==SecPlus2Recovery::Query::NONE;
					const int8_t encoded = encode_data(static_cast<uint16_t>(cmd),0,0,query_packet);
					if (encoded == no_reserved_code) return; // Try again after the application refills.
					if (encoded < 0) {
						++query_failures; recovery.sent(now,false); return;
					}
					query_cached=true;
				}
				const int8_t result=send_data(query_packet);
				if (result==-1) { ++tx_deferrals; next_command_time=now+100; return; }
				query_cached=false; next_command_time=now+100;
				if (result) ++query_failures;
				if (!query_is_extra || result) recovery.sent(now,result==0);
				if (query_is_extra) ask_for_openings=false;
			}

			void finish_release() {
				if (release_pending && buf.get_size() && enabled) {
					if (send_data(buf.get_head(),true)!=0) control_fault=true;
					buf.pop();
				}
				release_pending=false;
				while (buf.get_size()) buf.pop(); // never replay unsent actions after teardown
			}
			void stop() { finish_release(); enabled=false; }
			bool status_valid() const { return recovery.fresh(millis()); }
			const char *recovery_status() const { return recovery.description(); }
			bool controls_faulted() const { return control_fault; }
			bool command_pending() { return release_pending || buf.get_size() != 0; }
			uint32_t get_query_failures() const { return query_failures; }
			uint32_t get_write_failures() const { return write_failures; }
			uint32_t get_tx_deferrals() const { return tx_deferrals; }
			uint32_t get_status_age() const { return recovery.status_age(millis()); }
			uint32_t get_expired_commands() const { return expired_commands; }

			void reset_state() {
				finish_release();
				this->state = {};
				this->state.door_state = SecPlusCommon::DoorStatus::UNKNOWN;
				recovery.start(millis());
				query_cached=false; control_fault=false;
				next_command_time=0; reader=SecPlusReader();
			}

			bool detect() {
				if (!client_id) return false;
				this->begin();
				state_callback_t cb_backup = this->state_callback;
				this->state_callback = NULL; // temporarily disable callback since we are only doing detection
				this->reset_state();

				GARAGELIB_PRINTLN(F("Verifying SecPlus 2.0..."));
				// Also clear timers and buffers for a clean test run
				this->next_command_time = 0;
				while(buf.get_size() > 0) buf.pop();

				uint32_t startTime = millis();
				// Run for up to 5 seconds
				while (millis() - startTime < 5000) {

					// Your proposal Step 3: Call loop() repeatedly
					this->loop();

					// Your proposal Step 4: Check if the door status is no longer unknown
					if (this->state.door_state != SecPlusCommon::DoorStatus::UNKNOWN) {
						GARAGELIB_PRINTLN(F("Verification PASSED: State updated via internal loop."));
						//SecPlusCommon::sw_serial->end(); // Release the serial port
						this->state_callback = cb_backup; // recover original callback function
						return true;
					}
					yield();
				}

				GARAGELIB_PRINTLN(F("Verification FAILED: No valid status after 5s."));
				//SecPlusCommon::sw_serial->end(); // Release the serial port
				this->state_callback = cb_backup; // recover original callback function
				return false;
			}

			bool get_light_state() {
				return state.light_state;
			}

			bool get_lock_state() {
				return state.lock_state;
			}

			SecPlusCommon::DoorStatus get_door_state() {
				return state.door_state;
			}

			bool get_obstruction_state() {
				return state.obstruction_state;
			}

			uint16_t get_opening_count() {
				return state.openings;
			}

		private:
			uint32_t client_id;
			bool started = false;
			bool (*code_source)(uint32_t &) = nullptr;
			static constexpr int8_t no_reserved_code = -3;
			uint32_t rolling_code = 0;
			bool check_collision;
			bool ask_for_status = false, ask_for_openings=false;
			bool enabled=false, control_fault=false, release_pending=false;
			bool query_cached=false, query_is_extra=false;
			uint8_t query_packet[SEC2_PACKET_SIZE]{};
			uint32_t queued_ms=0, pressed_ms=0, query_failures=0, write_failures=0, tx_deferrals=0, expired_commands=0;
			SecPlus2Recovery::Session recovery;

			state_struct_t state {
				door_state: SecPlusCommon::DoorStatus::UNKNOWN,
				light_state: false,
				lock_state: false,
				obstruction_state: false,
				motor_state: false,
				button_state: false,
				battery_state: false,
				learn_state: false,
				openings: 0,
			};

			int rx_pin;
			int tx_pin;
			SecPlusReader reader;
			NEW_COMMAND_BUFFER(internal_buffer, SEC2_PACKET_SIZE, COMMAND_BUFFER_CAPACITY);
			SecPlusCommon::CommandBuffer buf = SecPlusCommon::CommandBuffer(SEC2_PACKET_SIZE, COMMAND_BUFFER_CAPACITY, internal_buffer);
			uint32_t next_command_time=0;

			state_callback_t state_callback = NULL;


			void update_callback() {
				if (state_callback) state_callback(state);
			}

			int8_t queue_command(Command command, uint8_t data_low, uint16_t data_high, uint16_t delay) {
				if (!client_id) return -1;
				const bool release=command==Command::DOOR_ACTION && !(data_high & 1);
				if (!enabled || control_fault || !recovery.ready(millis()) || query_cached ||
				    (buf.get_size() && !release)) return -1;
				if (!buf.get_size()) queued_ms=millis();
				uint8_t *packet = buf.push_next();
				if (packet) {
					*packet = delay >> 8;
					*(packet + 1) = delay & 0xFF;
					const int8_t result = encode_data(static_cast<uint16_t>(command), data_low, data_high, packet + SecPlusCommon::metadata_size);
					if (result < 0) buf.discard_tail();
					return result;
				} else {
					return -1;
				}
			}

			int8_t send_data(uint8_t *packet, bool force=false) {
				if(!SecPlusCommon::sw_serial) return -1;
				// Use mosfet to pull bus low (open drain) to take control of bus
				digitalWrite(tx_pin, HIGH);
				delayMicroseconds(1300);
				digitalWrite(tx_pin, LOW);
				delayMicroseconds(130);

				// Check if there is a bus collision
				if (!force && check_collision && digitalRead(rx_pin)) return -1;


				#ifdef GARAGELIB_DEBUG
				uint32_t r = 0;
				uint64_t i = 0;
				uint16_t c = 0;
				uint32_t p = 0;
				decode_wireline_command(packet, &r, &i, &c, &p);
				GARAGELIB_PRINT_TAG;
				Serial.print(F("[OUTGOING PACKET] Rolling code: "));
				Serial.print(r);
				Serial.print(F(" id: "));
				Serial.print(i, HEX);
				Serial.print(F(" command: "));
				Serial.print(c, HEX);
				Serial.print(F(" payload: "));
				Serial.print(p, HEX);
				Serial.println(".");

				GARAGELIB_PRINT_TAG;
				Serial.print(F("Sending packet: ["));
				for (int i = 0; i < SEC2_PACKET_SIZE; i++) {
					Serial.print(packet[i], HEX);
				}
				Serial.println("]");
				#endif

				const bool complete=SecPlusCommon::sw_serial->write(packet, SEC2_PACKET_SIZE)==SEC2_PACKET_SIZE;
				delayMicroseconds(100);

				return complete ? 0 : -2;
			}

			int8_t encode_data(uint16_t command, uint8_t data_low, uint16_t data_high, uint8_t* packet) {
				// Pairty from ratgdo seems to be unused so data is encoded without it
				uint64_t fixed = client_id | (((uint64_t) command & 0xF00) << 24);
				uint32_t data = (command & 0xFF) | (((uint64_t) data_low & 0xF) << 8) | ((uint64_t) data_high << 16);
				if (code_source) {
					uint32_t code;
					if (!code_source(code)) return no_reserved_code;
					return encode_wireline(code, fixed, data, packet);
				}
				int8_t res = encode_wireline(rolling_code, fixed, data, packet);
				rolling_code = (rolling_code + 1) & 0xfffffff;
				return res;
			}

			int8_t process_packet(uint8_t* packet, bool from_bus=true) {
				uint32_t rolling;
				uint64_t fixed;
				uint32_t data;
				int8_t err = decode_wireline(packet, &rolling, &fixed, &data);
				if (err < 0) return err;
				if (from_bus && uint32_t(fixed)==client_id) return 0;

				Command command = static_cast<Command>(((fixed >> 24) & 0xf00) | (data & 0xff));

				switch (command) {
					case Command::STATUS:
						if (((data>>8)&15)<1 || ((data>>8)&15)>5) return -1;
						if (from_bus) recovery.status(millis());
						state.door_state = static_cast<SecPlusCommon::DoorStatus>((data >> 8) & 0xF);
						state.obstruction_state = !((data >> 22) & 0x1); // invert the logic as this seems to be active low
						state.lock_state = (data >> 24) & 0x1;
						state.light_state = (data >> 25) & 0x1;
						update_callback();
						break;
					case Command::LOCK:
						switch ((data >> 8) & 0b11) {
							case 0b00:
								state.lock_state = false;
								break;
							case 0b01:
								state.lock_state = true;
								break;
							case 0b10:
								state.lock_state = !state.lock_state;
								break;
							case 0b11:
								// Unknown
								break;
						}
						update_callback();
						break;
					case Command::LIGHT:
						switch ((data >> 8) & 0b11) {
							case 0b00:
								state.light_state = false;
								break;
							case 0b01:
								state.light_state = true;
								break;
							case 0b10:
								state.light_state = !state.light_state;
								break;
							case 0b11:
								// Unknown
								break;
						}
						update_callback();
						break;
					case Command::OPENINGS:
						// Openings is stored in the higher 2 bytes as a little endian unsigned short
						state.openings = ((data >> 8) & 0xFF00) | ((data >> 24) & 0xFF);
						update_callback();
						break;
					case Command::PAIR_3_RESP:
					case Command::OBST_1:
						ask_for_status = true; // possible obstruction detected, request status asap
						break;
					default:
						// Unknown command
						break;
				}

				return 0;
			}
	};
}

namespace SecPlus1 {
	// From gdolib
	// Send packet each 250 ms
	const uint8_t wall_panel_commands[] = { 0x35, 0x35, 0x35, 0x35, 0x33, 0x33, 0x53, 0x53, 0x38,
									0x3A, 0x3A, 0x3A, 0x39, 0x38, 0x3A, 0x38, 0x3A, 0x39, 0x3A };

	enum class Command : uint8_t
	{
		DOOR_BUTTON_PRESS = 0x30,
		DOOR_BUTTON_RELEASE = 0x31,
		LIGHT_BUTTON_PRESS = 0x32,
		LIGHT_BUTTON_RELEASE = 0x33,
		LOCK_BUTTON_PRESS = 0x34,
		LOCK_BUTTON_RELEASE = 0x35,

		UNKOWN_0X36 = 0x36,
		UNKNOWN_0X37 = 0x37,

		DOOR_STATUS = 0x38,
		OBSTRUCTION_STATUS = 0x39, // this is not proven
		LIGHT_LOCK_STATUS = 0x3A,
		UNKNOWN = 0xFF
	};

	enum class PanelEmuStatus : uint8_t
	{
		INACTIVE = 0,
		ACTIVE = 1,
		DETECTING = 2
	};

	typedef struct {
		SecPlusCommon::DoorStatus door_state;
		bool light_state;
		bool lock_state;
		bool obstruction_state;
		bool door_valid=false, light_lock_valid=false, obstruction_valid=false;
	} state_struct_t;

	typedef void (*state_callback_t)(state_struct_t state);

	const size_t COMMAND_BUFFER_CAPACITY = 20;

	class Garage {
		public:
			Garage(int rx_pin, int tx_pin, bool check_collision = true) {
				this->check_collision = check_collision;
				this->rx_pin = rx_pin;
				this->tx_pin = tx_pin;
			}

			void begin() {
				stop();
				SecPlusCommon::delete_sw_serial();
				SecPlusCommon::sw_serial = new SoftwareSerial();
				// Start Serial with 8 bits even parity parity 1 stop bit and inverted
				SecPlusCommon::sw_serial->begin(1200, SWSERIAL_8E1, rx_pin, tx_pin, true);
				running=true;
				this->reset_state();
			}

			void enable_callback(state_callback_t callback) {
				this->state_callback = callback;
			}

			int8_t request_door_status() {
				return queue_command(Command::DOOR_STATUS, 100);
			}

			int8_t request_obstruction_status() {
				return queue_command(Command::OBSTRUCTION_STATUS, 100);
			}

			int8_t request_light_lock_status() {
				return queue_command(Command::LIGHT_LOCK_STATUS, 100);
			}

			int8_t toggle_lock() { return request_action(0x34,0x35); }
			int8_t toggle_light() { return request_action(0x32,0x33); }
			int8_t toggle_door() { return request_action(0x30,0x31); }
			// True from a queued press until its last release byte has been sent.
			bool command_pending() const { return pending_press || releases_left; }
			void set_panel_emulation_disabled(bool disabled) { panel_emulation_disabled = disabled; }

			void loop() {
				if (!running || !SecPlusCommon::sw_serial) return;
				pump();
				const uint32_t now=millis();
				receiver.tick(now);
				publish_receiver();
				const bool backlog=SecPlusCommon::sw_serial->available()>0;
#ifdef OG_SEC1_DIAGNOSTICS
				++diagnostic.loops;
				if (receiver.gap.ready(now)) ++diagnostic.gap_ready_loops;
#endif
				if (releases_left) {
					// Once possibly pressed, never wait indefinitely for a quiet bus.
					const bool overdue=uint32_t(now-pressed_ms)>=1000;
					if (uint32_t(now-last_action_ms)>=40 && (!backlog || overdue)) {
						if (!send_data(&release_byte)) control_fault=true;
						--releases_left; last_action_ms=now;
						if (!releases_left) action_result=control_fault ? "Delivery uncertain; reboot required" : "Transmitted (not acknowledged)";
					}
					return;
				}
				if (panel_emu_status==PanelEmuStatus::DETECTING) {
					if (receiver.observed) panel_emu_status=PanelEmuStatus::INACTIVE;
					else if (uint32_t(now-panel_detection_start)>20000) panel_emu_status=PanelEmuStatus::ACTIVE;
				}
				if (pending_press) {
					if (uint32_t(now-request_ms)>=2000) {
						pending_press=0; ++expired_commands;
						action_result="Bus wait expired; no command";
						return;
					}
					if (panel_emu_status==PanelEmuStatus::DETECTING || receiver.panel37 || control_fault ||
					    backlog || !command_idle(now)) {
#ifdef OG_SEC1_DIAGNOSTICS
						uint16_t mask=0;
						if (panel_emu_status==PanelEmuStatus::DETECTING) mask|=1;
						if (receiver.panel37) mask|=2;
						if (control_fault) mask|=4;
						if (backlog) mask|=8;
						if (receiver.request) mask|=16;
						if (uint32_t(now-receiver.last_byte)<(panel_emu_status==PanelEmuStatus::INACTIVE?10U:50U)) mask|=32;
						if (tx_seen && uint32_t(now-last_tx_ms)<50) mask|=64;
						if (digitalRead(rx_pin)) mask|=128;
						if (panel_emu_status==PanelEmuStatus::INACTIVE && !receiver.gap.ready(now)) mask|=256;
						diagnostic.last_block=mask;
						for (unsigned i=0;i<9;++i) if(mask & (1U<<i)) ++diagnostic.blocked[i];
#endif
						++tx_deferrals; return;
					}
					const uint8_t press=pending_press; pending_press=0;
					// A short write may have delivered a press: never replay it.
					releases_left=2; pressed_ms=last_action_ms=now;
					receiver.gap.reset();
					if (!send_data(&press)) control_fault=true;
					action_result=control_fault ? "Delivery uncertain; releasing" : "Press transmitted; releasing";
					return;
				}
				if (backlog || receiver.panel37 || !quiet(now,50)) return;
				// Querying may continue after a control fault; no new actions may start.
				if (buf.get_size()) {
					const uint16_t wait=buf.get_delay();
					if ((int32_t)(now-next_command_time)>=0) {
						send_data(buf.get_head()); buf.pop();
						next_command_time=now+wait;
					}
					return;
				}
				if (panel_emu_status==PanelEmuStatus::ACTIVE && (int32_t)(now-next_sync_time)>=0) {
					uint8_t command=wall_panel_commands[emulation_command_index];
					send_data(&command);
					if (++emulation_command_index==18) emulation_command_index=15;
				}
			}

			void finish_release() {
				// Lifecycle teardown has no future loop in which to finish the tail.
				while (releases_left && SecPlusCommon::sw_serial) {
					if (!send_data(&release_byte)) control_fault=true;
					--releases_left;
					action_result=control_fault ? "Delivery uncertain; reboot required" : "Transmitted (not acknowledged)";
				}
				if (pending_press) action_result="Canceled for maintenance; no command";
				pending_press=0;
			}

			void stop() {
				finish_release();
				running=false;
				receiver.loss();
				publish_receiver();
			}

			void reset_state() {
				const bool was_running=running;
				stop();
				running=was_running;
				receiver=SecPlus1Rx::Receiver{};
				while (buf.get_size()) buf.pop();
				emulation_command_index=0; next_sync_time=next_command_time=0;
				control_fault=false; action_result="Idle";
				this->state = {}; // clear all fields
				this->state.door_state = SecPlusCommon::DoorStatus::UNKNOWN;
				this->current_command = 0;
				this->panel_emu_status = panel_emulation_disabled ? PanelEmuStatus::INACTIVE : PanelEmuStatus::DETECTING;
				this->panel_detection_start = millis();
			}

			bool detect() {
				this->begin();
				state_callback_t cb_backup = this->state_callback;
				this->state_callback = NULL; // temporarily disable callback since we are only doing detection
				this->reset_state();

				// --- PHASE 1: Passive Listening (2.5 seconds) ---
				// Listen for an existing wall panel, which is usually very chatty.
				GARAGELIB_PRINTLN(F("Verifying Sec+ 1.0 -- Phase 1: Passively listening for existing panel..."));
				unsigned long phase1_startTime = millis();
				while (millis() - phase1_startTime < 2500) {
					receiver.tick(millis());
					if (SecPlusCommon::sw_serial->available()) {
						read_byte();
						// Check if we received and decoded a valid status packet
						if (this->state.door_state != SecPlusCommon::DoorStatus::UNKNOWN) {
							GARAGELIB_PRINTLN(F("Verification PASSED (Passive): Existing Sec+ 1.0 panel detected."));
							//SecPlusCommon::sw_serial->end(); // Release the serial port
							this->state_callback = cb_backup; // recover original callback function
							return true;
						}
					}
					yield();
				}
				if (panel_emulation_disabled) {
					GARAGELIB_PRINTLN(F("Verification stopped: panel emulation is disabled and no panel responded."));
					this->state_callback = cb_backup;
					return false;
				}

				// --- PHASE 2: Active Probing (5 seconds) ---
				// If Phase 1 failed, actively emulate a wall panel to get a response from the opener.
				GARAGELIB_PRINTLN(F("Verifying Sec+ 1.0 -- Phase 2: No panel detected, actively probing opener..."));
				unsigned long phase2_startTime = millis();
				uint32_t last_emulation_time = 0;
				uint8_t emulation_command_index = 0;

				while (millis() - phase2_startTime < 5000) {
					receiver.tick(millis());
					if (SecPlusCommon::sw_serial->available()) {
						read_byte();
						if (this->state.door_state != SecPlusCommon::DoorStatus::UNKNOWN) {
							GARAGELIB_PRINTLN(F("Verification PASSED (Active): Opener responded to probe."));
							//SecPlusCommon::sw_serial->end(); // Release the serial port
							this->state_callback = cb_backup;
							return true;
						}
					} else { // Emulation Sender: Send a command every 250ms
						if (millis() - last_emulation_time >= 250 && quiet(millis(),50)) {
							last_emulation_time = millis();
							uint8_t command_to_send = wall_panel_commands[emulation_command_index];
							send_data(&command_to_send);
							emulation_command_index++;
							if (emulation_command_index == 18) {
								emulation_command_index = 15;
							}
						}
					}
					yield();
				}

				GARAGELIB_PRINTLN(F("Verification FAILED: No Sec+ 1.0 communication detected."));
				//SecPlusCommon::sw_serial->end(); // Release the serial port
				this->state_callback = cb_backup;
				return false;
			}

			bool get_light_state() {
				return state.light_state;
			}

			bool get_lock_state() {
				return state.lock_state;
			}

			SecPlusCommon::DoorStatus get_door_state() {
				return state.door_state;
			}

			bool get_obstruction_state() {
				return state.obstruction_state;
			}

			uint8_t get_panel_emu_status() {
				return static_cast<uint8_t>(panel_emu_status);
			}

			bool door_valid() const { return receiver.door.valid; }
			bool light_lock_valid() const { return receiver.light_lock.valid; }
			bool obstruction_valid() const { return receiver.obstruction_valid; }
			const char *get_action_result() const { return action_result; }
#ifdef OG_SEC1_DIAGNOSTICS
			struct Diagnostic {
				uint32_t loops=0, gap_ready_loops=0, blocked[9]{};
				uint16_t last_block=0;
			} diagnostic;
			const SecPlus1Rx::Gap &diagnostic_gap() const { return receiver.gap; }
#endif
			const char *get_panel_description() const {
				if (panel_emulation_disabled) return "Disabled";
				if (receiver.panel37) return "0x37 panel unsupported; disconnect smart panel";
				if (receiver.gap.insufficient(millis())) return "Panel timing insufficient for commands; disconnect smart panel";
				if (panel_emu_status==PanelEmuStatus::ACTIVE) return "Emulating wall panel";
				if (panel_emu_status==PanelEmuStatus::INACTIVE) return "Existing wall panel";
				return "Detecting wall panel";
			}
			uint32_t get_parity_errors() const { return receiver.parity_errors; }
			uint32_t get_overflows() const { return receiver.overflows; }
			uint32_t get_door_age() const { return receiver.door.valid ? uint32_t(millis()-receiver.door.confirmed_ms) : UINT32_MAX; }
			uint32_t get_light_lock_age() const { return receiver.light_lock.valid ? uint32_t(millis()-receiver.light_lock.confirmed_ms) : UINT32_MAX; }
			uint32_t get_invalid_frames() const { return receiver.invalid_frames; }
			uint32_t get_tx_deferrals() const { return tx_deferrals; }
			uint32_t get_expired_commands() const { return expired_commands; }

		private:
			SecPlus1Rx::Receiver receiver;
			uint8_t pending_press=0, release_byte=0, releases_left=0;
			uint32_t request_ms=0, pressed_ms=0, last_action_ms=0, last_tx_ms=0;
			uint32_t tx_deferrals=0, expired_commands=0;
			bool control_fault=false, tx_seen=false, running=false;
			const char *action_result="Idle";

			bool quiet(uint32_t now, uint32_t idle) const {
				return !receiver.request && uint32_t(now-receiver.last_byte)>=idle &&
				       (!tx_seen || uint32_t(now-last_tx_ms)>=50) && !digitalRead(rx_pin);
			}
			bool command_idle(uint32_t now) const {
				if (panel_emu_status==PanelEmuStatus::INACTIVE)
					return quiet(now,10) && receiver.gap.ready(now);
				return quiet(now,50);
			}
			int8_t request_action(uint8_t press, uint8_t release) {
				if (pending_press || releases_left) return -1; // preserve active request's result
				if (control_fault) { action_result="Delivery uncertain; reboot required"; return -1; }
				if (receiver.panel37) { action_result="Unsupported panel; no command"; return -1; }
				if (!running || !SecPlusCommon::sw_serial) { action_result="Transport unavailable; no command"; return -1; }
				pending_press=press; release_byte=release; request_ms=millis();
				action_result="Waiting for bus"; return 0;
			}
			void read_byte() {
				const int byte=SecPlusCommon::sw_serial->read();
				if (byte<0) return;
				receiver.feed(uint8_t(byte),SecPlusCommon::sw_serial->readParity(),millis());
				publish_receiver();
			}
			void pump() {
				if (SecPlusCommon::sw_serial->overflow()) { ++receiver.overflows; receiver.loss(); }
				for (unsigned n=0;n<32 && SecPlusCommon::sw_serial->available();++n) read_byte();
			}
			void publish_receiver() {
				SecPlusCommon::DoorStatus door=SecPlusCommon::DoorStatus::UNKNOWN;
				if (receiver.door.valid) {
					switch (receiver.door.value) {
						case 0: door=SecPlusCommon::DoorStatus::STOPPED; break;
						case 1: door=SecPlusCommon::DoorStatus::OPENING; break;
						case 2: door=SecPlusCommon::DoorStatus::OPEN; break;
						case 4: door=SecPlusCommon::DoorStatus::CLOSING; break;
						case 5: door=SecPlusCommon::DoorStatus::CLOSED; break;
					}
				}
				const bool light=receiver.light_lock.valid ? (receiver.light_lock.value & 4)!=0 : state.light_state;
				const bool lock=receiver.light_lock.valid ? (receiver.light_lock.value & 8)==0 : state.lock_state;
				const bool obstruction=receiver.obstruction_valid ? receiver.obstruction : state.obstruction_state;
				const bool changed=door!=state.door_state || light!=state.light_state || lock!=state.lock_state ||
					obstruction!=state.obstruction_state || receiver.door.valid!=state.door_valid ||
					receiver.light_lock.valid!=state.light_lock_valid || receiver.obstruction_valid!=state.obstruction_valid;
				state.door_state=door; state.light_state=light; state.lock_state=lock; state.obstruction_state=obstruction;
				state.door_valid=receiver.door.valid; state.light_lock_valid=receiver.light_lock.valid;
				state.obstruction_valid=receiver.obstruction_valid;
				if (changed) update_callback();
			}
			uint32_t client_id;
			bool check_collision;
			PanelEmuStatus panel_emu_status = PanelEmuStatus::DETECTING;
			bool panel_emulation_disabled = false;
			uint32_t panel_detection_start = 0;

			state_struct_t state {
				door_state: SecPlusCommon::DoorStatus::UNKNOWN,
				light_state: false,
				lock_state: false,
				obstruction_state: false,
			};

			int rx_pin;
			int tx_pin;

			uint8_t current_command = 0;

			NEW_COMMAND_BUFFER(internal_buffer, 1, COMMAND_BUFFER_CAPACITY);
			SecPlusCommon::CommandBuffer buf = SecPlusCommon::CommandBuffer(1, COMMAND_BUFFER_CAPACITY, internal_buffer);
			uint32_t next_command_time=0;
			uint32_t next_sync_time=0;
			uint8_t emulation_command_index = 0;
			state_callback_t state_callback = NULL;


			void update_callback() {
				if (state_callback) state_callback(state);
			}

			int8_t queue_command(Command command, uint16_t delay) {
				uint8_t *packet = buf.push_next();
				if (packet) {
					*packet = delay >> 8;
					*(packet + 1) = delay & 0xFF;
					*(packet + SecPlusCommon::metadata_size) = static_cast<uint8_t>(command);
					return 0;
				} else {
					return -1;
				}
			}

			bool send_data(const uint8_t *packet) {
				if (!SecPlusCommon::sw_serial) return false;
				const bool ok=SecPlusCommon::sw_serial->write(packet,1)==1;
				last_tx_ms=millis(); tx_seen=true; next_sync_time=last_tx_ms+250;
				delayMicroseconds(100);
				return ok;
			}
	};
}

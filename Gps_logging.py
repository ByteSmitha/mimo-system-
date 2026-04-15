import time
import csv
from pymavlink import mavutil

# --- CONFIGURATION ---
CONNECTION_STRING = 'udpin:0.0.0.0:14550'
LOG_FILENAME = "gdt_combined_log.csv"
WINDOW_SIZE = 5

class GDTTracker:
    def __init__(self):
        print(f"Connecting to {CONNECTION_STRING}...")
        self.master = mavutil.mavlink_connection(CONNECTION_STRING)
        self.master.wait_heartbeat()
        print("Heartbeat received! System ID: {0}, Component ID: {1}".format(
            self.master.target_system, self.master.target_component))

        # Internal State
        self.lat_history = []
        self.lon_history = []
        self.current_state = {
            'raw_lat': 0.0, 'raw_lon': 0.0,
            'smooth_lat': 0.0, 'smooth_lon': 0.0,
            'range_cm': 0
        }

        # Setup CSV Logging
        self.log_file = open(LOG_FILENAME, 'w', newline='')
        self.writer = csv.writer(self.log_file)
        self.writer.writerow(['Timestamp', 'Raw_Lat', 'Raw_Lon', 'Smooth_Lat', 'Smooth_Lon', 'Range_cm'])

    def enable_ranging_everywhere(self):
        """Requests specific message intervals from the flight controller."""
        print("Requesting Telemetry Streams...")
        # Request DISTANCE_SENSOR at 10Hz
        self.master.mav.command_long_send(
            self.master.target_system, self.master.target_component,
            mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
            mavutil.mavlink.MAVLINK_MSG_ID_DISTANCE_SENSOR, 100000, 
            0, 0, 0, 0, 0
        )

    def moving_average(self, new_val, history):
        if new_val == 0: return 0 # Ignore zero-point glitches
        history.append(new_val)
        if len(history) > WINDOW_SIZE:
            history.pop(0)
        return sum(history) / len(history)

    def log_current_state(self):
        """Helper to write the latest known data to CSV."""
        self.writer.writerow([
            time.time(), 
            self.current_state['raw_lat'], 
            self.current_state['raw_lon'],
            self.current_state['smooth_lat'], 
            self.current_state['smooth_lon'],
            self.current_state['range_cm']
        ])

    def run(self):
        self.enable_ranging_everywhere()
        print("Tracker running. Press Ctrl+C to stop.")
        
        try:
            while True:
                msg = self.master.recv_match(blocking=True, timeout=1.0)
                if not msg:
                    continue

                msg_type = msg.get_type()

                if msg_type == 'GLOBAL_POSITION_INT':
                    # GPS check: Ignore if lat/lon are exactly 0 (no fix)
                    if msg.lat == 0 and msg.lon == 0:
                        continue
                        
                    self.current_state['raw_lat'] = msg.lat / 1e7
                    self.current_state['raw_lon'] = msg.lon / 1e7
                    
                    self.current_state['smooth_lat'] = self.moving_average(self.current_state['raw_lat'], self.lat_history)
                    self.current_state['smooth_lon'] = self.moving_average(self.current_state['raw_lon'], self.lon_history)
                    
                    print(f"[POS] {self.current_state['smooth_lat']:.6f}, {self.current_state['smooth_lon']:.6f}")
                    self.log_current_state()

                elif msg_type == 'DISTANCE_SENSOR':
                    self.current_state['range_cm'] = msg.current_distance
                    print(f"[RANGE] {msg.current_distance} cm")
                    # Log on range update too, so we don't miss high-speed distance changes
                    self.log_current_state()

                elif msg_type == 'SYSTEM_TIME':
                    if msg.time_unix_usec > 0:
                        print(f"[TIME] Synced: {msg.time_unix_usec}")

        except KeyboardInterrupt:
            print("\nLogging stopped.")
        finally:
            self.log_file.close()

if __name__ == "__main__":
    tracker = GDTTracker()
    tracker.run()
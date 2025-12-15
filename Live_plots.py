import matplotlib.pyplot as plt
import matplotlib.animation as animation
import paho.mqtt.client as mqtt
import pandas as pd
from collections import deque
from scipy.signal import butter, lfilter
import time

# ========== MQTT Settings ==========
MQTT_BROKER = "broker.hivemq.com"
MQTT_PORT = 1883
ACCEL_TOPIC = "modulino/acceleration"
GYRO_TOPIC = "modulino/gyroscope"
EMG_TOPIC = "EMG/Activation"
FORCE_TOPIC = "Forceplate/Distribution"

# ========== Data storage (keep last 500 samples) ==========
MAX_SAMPLES = 500
timestamps = deque(maxlen=MAX_SAMPLES)
x, y, z = deque(maxlen=MAX_SAMPLES), deque(maxlen=MAX_SAMPLES), deque(maxlen=MAX_SAMPLES)
roll, pitch, yaw = deque(maxlen=MAX_SAMPLES), deque(maxlen=MAX_SAMPLES), deque(maxlen=MAX_SAMPLES)
emg_value = deque(maxlen=MAX_SAMPLES)
leftforce, rightforce, totalforce = deque(maxlen=MAX_SAMPLES), deque(maxlen=MAX_SAMPLES), deque(maxlen=MAX_SAMPLES)
vx,dx = deque(maxlen=MAX_SAMPLES), deque(maxlen=MAX_SAMPLES)

# ========== MQTT Callbacks ==========
def on_connect(client, userdata, flags, rc, properties=None):
    print(f"Connected to MQTT Broker with result code {rc}")
    client.subscribe(ACCEL_TOPIC, qos=1)
    client.subscribe(GYRO_TOPIC, qos=1)
    client.subscribe(EMG_TOPIC, qos=1)
    client.subscribe(FORCE_TOPIC, qos=1)
    print(f"Subscribed to:\n -{ACCEL_TOPIC}\n -{GYRO_TOPIC}\n -{EMG_TOPIC}\n -{FORCE_TOPIC}")
    print("\nReceiving data...\n")

def on_message(client, userdata, msg):
    try:
        payload = msg.payload.decode()
        values = [float(v) for v in payload.split(',')]

        if msg.topic == ACCEL_TOPIC and len(values) == 3:
            timestamps.append(time.time())
            x.append(values[0]); y.append(values[1]); z.append(values[2])

        elif msg.topic == GYRO_TOPIC and len(values) == 3:
            roll.append(values[0]); pitch.append(values[1]); yaw.append(values[2])

        elif msg.topic == EMG_TOPIC and len(values) == 1:
            emg_value.append(values[0])

        elif msg.topic == FORCE_TOPIC and len(values) == 3:
            leftforce.append(values[0]); rightforce.append(values[1]); totalforce.append(values[2])

    except Exception as e:
        print(f"Error parsing message: {e}")

def create_dataframe():
    min_len = min(len(timestamps), len(x), len(y), len(z),
                  len(roll), len(pitch), len(yaw),
                  len(emg_value),
                  len(leftforce), len(rightforce), len(totalforce))
    if min_len == 0:
        return pd.DataFrame()

    df = pd.DataFrame({
        'timestamp': list(timestamps)[-min_len:],
        'x': list(x)[-min_len:], 'y': list(y)[-min_len:], 'z': list(z)[-min_len:],
        'roll': list(roll)[-min_len:], 'pitch': list(pitch)[-min_len:], 'yaw': list(yaw)[-min_len:],
        'emg_value': list(emg_value)[-min_len:],
        'leftforce': list(leftforce)[-min_len:], 'rightforce': list(rightforce)[-min_len:], 'totalforce': list(totalforce)[-min_len:]
    })
    df['datetime'] = pd.to_datetime(df['timestamp'], unit='s')
    return df

# ========== MQTT Initialization ==========
mqtt_client = mqtt.Client(callback_api_version=mqtt.CallbackAPIVersion.VERSION2)
mqtt_client.on_connect = on_connect
mqtt_client.on_message = on_message

print(f"Connecting to MQTT broker at {MQTT_BROKER}...")
mqtt_client.connect(MQTT_BROKER, MQTT_PORT, 60)
mqtt_client.loop_start()

# ========== Visualization ==========
plt.style.use("seaborn-v0_8-darkgrid")
fig, axs = plt.subplots(4, 1, figsize=(12, 10))
fig.suptitle("Real-Time Sensor Data", fontsize=16)
(ax_accel, ax_gyro, ax_emg, ax_force) = axs

# Initialize line objects
line_ax, = ax_accel.plot([], [], label="ax", linewidth=2)
line_ay, = ax_accel.plot([], [], label="ay", linewidth=2)
line_az, = ax_accel.plot([], [], label="az", linewidth=2)

line_roll, = ax_gyro.plot([], [], label="roll", linewidth=2)
line_pitch, = ax_gyro.plot([], [], label="pitch", linewidth=2)
line_yaw, = ax_gyro.plot([], [], label="yaw", linewidth=2)

line_emg, = ax_emg.plot([], [], label="EMG", color='orange', linewidth=2)

line_lf, = ax_force.plot([], [], label="Left Force", linewidth=2)
line_rf, = ax_force.plot([], [], label="Right Force", linewidth=2)
line_tf, = ax_force.plot([], [], label="Total Force", linestyle='--', linewidth=2)

# Axis labels, legends - FIXED RANGES based on your data
ax_accel.set_ylabel("Accel (m/s²)", fontsize=11)
ax_accel.legend(loc="upper right")
ax_accel.set_ylim(-0.02, 1.02)  # Centered around 1g with small variations

ax_gyro.set_ylabel("Gyro (°/s)", fontsize=11)
ax_gyro.legend(loc="upper right")
ax_gyro.set_ylim(-2, 2)  # Covers your ±0.5 range with buffer

ax_emg.set_ylabel("EMG Value", fontsize=11)
ax_emg.legend(loc="upper right")
# ax_emg.set_ylim(109900, 110200)  # Centered around 110,000
ax_emg.set_ylim(80900, 150000)

ax_force.set_ylabel("Force (N)", fontsize=11)
ax_force.set_xlabel("Time (seconds ago)", fontsize=11)
ax_force.legend(loc="upper right")
ax_force.set_ylim(0,100)  # Covers negative forces

for ax in axs:
    ax.grid(True, alpha=0.3)

# ========== Update Function ==========
def update(frame):
    df = create_dataframe()
    if df.empty or len(df) < 2:
        return (line_ax, line_ay, line_az,
                line_roll, line_pitch, line_yaw,
                line_emg, line_lf, line_rf, line_tf)

    df = df.tail(500)
    
    # Use relative time (seconds ago) for x-axis
    current_time = df['timestamp'].iloc[-1]
    t = df['timestamp'] - current_time  # Negative values (seconds in the past)

    # Update Accel
    line_ax.set_data(t, df['x'])
    line_ay.set_data(t, df['y'])
    line_az.set_data(t, df['z'])

    # Update Gyro
    line_roll.set_data(t, df['roll'])
    line_pitch.set_data(t, df['pitch'])
    line_yaw.set_data(t, df['yaw'])

    # Update EMG
    line_emg.set_data(t, df['emg_value'])

    # Update Force
    line_lf.set_data(t, df['leftforce']/1000)
    line_rf.set_data(t, df['rightforce']/1000)
    line_tf.set_data(t, df['totalforce']/1000)

    # Dynamic x-axis (show last 30 seconds)
    if len(t) > 0:
        x_min = max(t.min(), -30)  # Show up to 30 seconds of history
        for ax in axs:
            ax.set_xlim(x_min, 0)

    return (line_ax, line_ay, line_az,
            line_roll, line_pitch, line_yaw,
            line_emg, line_lf, line_rf, line_tf)

# Animation with faster update rate for smoother visualization
ani = animation.FuncAnimation(fig, update, interval=100, blit=True, cache_frame_data=False)
plt.tight_layout()
plt.show()
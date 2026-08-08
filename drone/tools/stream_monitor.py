import sys
import time
import gi
gi.require_version('Gst', '1.0')
from gi.repository import Gst, GLib
import matplotlib.pyplot as plt
import matplotlib.animation as animation

Gst.init(None)

# Performance Data Storage for Live Plotting
time_data = []
fps_data = []
bitrate_data = []

# Initialize data file
with open("drone_perf_log.csv", "w") as f:
    f.write("Elapsed_Time_s,FPS,Data_Rate_Mbps\n")

start_time = time.time()
bytes_received = 0

def cb_have_data(pad, info):
    global bytes_received
    buf = info.get_buffer()
    if buf:
        bytes_received += buf.get_size()
    return Gst.PadProbeReturn.OK

# Build pipeline
pipeline_str = (
    "udpsrc port=5000 name=src ! application/x-rtp,payload=96 ! "
    "rtph264depay ! h264parse ! avdec_h264 ! fpsdisplaysink name=fps_sink text-overlay=true"
)
pipeline = Gst.parse_launch(pipeline_str)

src = pipeline.get_by_name("src")
src_pad = src.get_static_pad("src")
src_pad.add_probe(Gst.PadProbeType.BUFFER, cb_have_data)
fps_sink = pipeline.get_by_name("fps_sink")

print("Pipeline started! Displaying live graph. Press Ctrl+C or close graph to stop.")
pipeline.set_state(Gst.State.PLAYING)

# --- MATPLOTLIB LIVE GRAPH SETUP ---
fig, ax1 = plt.subplots(figsize=(8, 4))
ax2 = ax1.twinx()

def update_graph(frame):
    global bytes_received
    try:
        elapsed = round(time.time() - start_time, 1)
        fps = round(fps_sink.get_property("last-fps"), 2)
        mbps = round((bytes_received * 8) / 1_000_000, 3)
        bytes_received = 0 # Reset counter
        
        # Log to CSV
        with open("drone_perf_log.csv", "a") as f:
            f.write(f"{elapsed},{fps},{mbps}\n")
            
        # Append data for plotting
        time_data.append(elapsed)
        fps_data.append(fps)
        bitrate_data.append(mbps)
        
        # Limit lists to last 30 seconds to keep graph clean
        if len(time_data) > 30:
            time_data.pop(0)
            fps_data.pop(0)
            bitrate_data.pop(0)
            
        # Clear and redraw axes
        ax1.clear()
        ax2.clear()
        
        ax1.set_xlabel('Elapsed Time (s)')
        ax1.set_ylabel('FPS', color='tab:blue')
        ax1.plot(time_data, fps_data, color='tab:blue', marker='o', label='FPS')
        ax1.tick_params(axis='y', labelcolor='tab:blue')
        ax1.grid(True, linestyle=':', alpha=0.6)
        
        ax2.set_ylabel('Data Rate (Mbps)', color='tab:orange')
        ax2.plot(time_data, bitrate_data, color='tab:orange', marker='x', linestyle='--', label='Mbps')
        ax2.tick_params(axis='y', labelcolor='tab:orange')
        
        ax1.set_title(f"Live Drone Stats | Current FPS: {fps} | Current Bitrate: {mbps} Mbps", fontsize=11)
        
    except Exception as e:
        print("Error updating graph:", e)

# Matplotlib animation loop acts as our timer instead of GLib.timeout_add
ani = animation.FuncAnimation(fig, update_graph, interval=1000, cache_frame_data=False)

try:
    plt.show() # This blocks the main thread and acts as our main loop
finally:
    print("\nShutting down pipeline cleanly...")
    pipeline.set_state(Gst.State.NULL)


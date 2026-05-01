#!/usr/bin/env python3
"""
data_processor.py
Automated unified data processor for the Autonomous RC Car project.

Functionality:
1. Locates the most recent (or specified) ROS bag running session.
2. Converts the required MCAP/SQLite3 bag data to a Pandas DataFrame.
3. Generates performance plots (Linear/Angular Speeds and Line Error).
4. Generates MP4 videos from the saved session images for both raw and debug visions.
5. Saves all outputs neatly into the `outputs/` directory.

Usage:
    python3 data_processor.py                    # Auto-detects the latest run
    python3 data_processor.py run_2026-04-26_... # Processes a specific run folder

Requires:
    pip3 install pandas matplotlib pillow opencv-python mcap-ros2-support
"""

import argparse
import os
import sys
from pathlib import Path

# Try to import required external libraries, providing clear error messages if missing
try:
    import pandas as pd
    import matplotlib.pyplot as plt
    import matplotlib.gridspec as gridspec
    from PIL import Image, UnidentifiedImageError
    import cv2
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
except ImportError as e:
    print(f"ERROR: Missing dependency -> {e}")
    print("Please install missing dependencies via pip:")
    print("pip3 install pandas matplotlib pillow opencv-python mcap-ros2-support")
    sys.exit(1)


# -----------------------------------------------------------------------------
# Configuration Constants
# -----------------------------------------------------------------------------
PROJECT_ROOT = Path(__file__).resolve().parent
BAGS_DIR = PROJECT_ROOT / "data" / "bags" / "bags"
IMAGES_DIR = PROJECT_ROOT / "data" / "imagens" / "images"
OUTPUTS_DIR = PROJECT_ROOT / "outputs"


# -----------------------------------------------------------------------------
# Bag Parsing Functions
# -----------------------------------------------------------------------------
def get_message_type(type_str: str):
    return get_message(type_str)


def parse_bag_to_dataframe(bag_path: Path) -> pd.DataFrame:
    """Reads a ROS2 bag file and converts requested topics to a Pandas DataFrame."""
    print(f"[*] Reading bag data from: {bag_path}")
    
    # Auto-detect storage format (mcap vs sqlite3)
    files = list(bag_path.glob('*'))
    if any(f.suffix == '.mcap' for f in files):
        storage_id = 'mcap'
    else:
        storage_id = 'sqlite3'

    storage_options = rosbag2_py.StorageOptions(uri=str(bag_path), storage_id=storage_id)
    converter_options = rosbag2_py.ConverterOptions('', '')
    reader = rosbag2_py.SequentialReader()
    
    try:
        reader.open(storage_options, converter_options)
    except Exception as e:
        print(f"[-] ERROR initializing storage for URI: {bag_path}")
        print(f"    Details: {e}")
        return pd.DataFrame()

    topic_types = reader.get_all_topics_and_types()
    type_map = {t.name: t.type for t in topic_types}

    # Desired fields and their extraction logic
    extractors = {
        '/cmd_vel': [
            ('cmd_linear_x', lambda m: m.linear.x),
            ('cmd_angular_z', lambda m: m.angular.z)
        ],
        '/cmd_vel_auto': [
            ('auto_linear_x', lambda m: m.linear.x),
            ('auto_angular_z', lambda m: m.angular.z)
        ],
        '/line_error': [
            ('line_error', lambda m: m.data)
        ]
    }

    data_rows = []
    
    while reader.has_next():
        topic, data, timestamp = reader.read_next()
        if topic in extractors:
            msg_type = get_message_type(type_map[topic])
            msg = deserialize_message(data, msg_type)
            row = {'timestamp': timestamp * 1e-9}
            for col_name, func in extractors[topic]:
                row[col_name] = func(msg)
            data_rows.append(row)

    if not data_rows:
        print("[-] Bag is empty or missing desired topics.")
        return pd.DataFrame()

    df = pd.DataFrame(data_rows)
    df.sort_values('timestamp', inplace=True)
    df.set_index('timestamp', inplace=True)

    # Forward fill to synchronize publishing timestamps of the different topics
    df = df.ffill().dropna().reset_index()
    print(f"[+] Extracted {len(df)} synchronized data points.")
    return df


# -----------------------------------------------------------------------------
# Plotting Functions
# -----------------------------------------------------------------------------
def plot_data(df: pd.DataFrame, out_path: Path):
    """Generates technical plots of the collected data points."""
    print("[*] Generating performance plots...")
    
    t = df['timestamp'] - df['timestamp'].iloc[0]
    cols = df.columns.tolist()

    fig = plt.figure(figsize=(16, 10))
    fig.suptitle('Autonomous RC Car — Run Performance Analysis', fontsize=16, fontweight='bold')
    gs = gridspec.GridSpec(2, 2, figure=fig, hspace=0.35, wspace=0.25)

    # 1. Line tracking error
    ax1 = fig.add_subplot(gs[0, :])
    if 'line_error' in cols:
        ax1.plot(t, df['line_error'], color='steelblue', linewidth=1.0)
        ax1.axhline(0, color='gray', linewidth=0.5, linestyle='--')
        ax1.fill_between(t, df['line_error'], alpha=0.2, color='steelblue')
        ax1.set_title('Camera Line Error', fontsize=12)
        ax1.set_ylabel('Error (normalized −1...+1)')
        ax1.set_xlabel('Time (s)')
        ax1.set_ylim(-1.1, 1.1)
        ax1.grid(True, alpha=0.3)

    # 2. Linear speed
    ax2 = fig.add_subplot(gs[1, 0])
    if 'cmd_linear_x' in cols:
        ax2.plot(t, df['cmd_linear_x'], color='green', linewidth=1.2, label='/cmd_vel (Executed)')
    if 'auto_linear_x' in cols:
        ax2.plot(t, df['auto_linear_x'], color='limegreen', linewidth=0.8,
                 linestyle='--', label='/cmd_vel_auto (PID Output)')
    ax2.set_title('Linear Speed', fontsize=12)
    ax2.set_ylabel('Speed (m/s)')
    ax2.set_xlabel('Time (s)')
    ax2.legend(fontsize=9)
    ax2.grid(True, alpha=0.3)

    # 3. Angular speed (steering)
    ax3 = fig.add_subplot(gs[1, 1])
    if 'cmd_angular_z' in cols:
        ax3.plot(t, df['cmd_angular_z'], color='tomato', linewidth=1.2, label='/cmd_vel (Executed)')
    if 'auto_angular_z' in cols:
        ax3.plot(t, df['auto_angular_z'], color='salmon', linewidth=0.8,
                 linestyle='--', label='/cmd_vel_auto (PID Output)')
    ax3.axhline(0, color='gray', linewidth=0.5, linestyle='--')
    ax3.set_title('Angular Speed (Steering)', fontsize=12)
    ax3.set_ylabel('Rotation (rad/s)')
    ax3.set_xlabel('Time (s)')
    ax3.legend(fontsize=9)
    ax3.grid(True, alpha=0.3)

    plt.savefig(out_path, dpi=150, bbox_inches='tight')
    plt.close()
    print(f"[+] Plot saved successfully -> {out_path.name}")


# -----------------------------------------------------------------------------
# Video Generation Functions
# -----------------------------------------------------------------------------
def generate_gif(image_dir: Path, img_type: str, fps: int, out_path: Path):
    """Parses JPEG sequences and renders them into an animated GIF."""
    pattern = f'{img_type}_*.jpg'
    files = sorted(image_dir.glob(pattern))

    if not files:
        print(f"[-] No frames found for type '{img_type}'.")
        return

    print(f"[*] Compiling {len(files)} {img_type} frames into GIF video (at {fps} fps)...")
    
    valid_frames = []
    
    # Filter broken images using PIL
    for f in files:
        try:
            with Image.open(f) as img:
                img.verify()
            valid_frames.append(str(f))
        except (UnidentifiedImageError, OSError):
            continue
            
    if not valid_frames:
        print("[-] Verification failed: All images were corrupted.")
        return

    frames = [Image.open(f) for f in valid_frames]
    duration = int(1000 / fps)
    
    frames[0].save(
        out_path,
        save_all=True,
        append_images=frames[1:],
        duration=duration,
        loop=0,
        optimize=True
    )
    print(f"[+] Video generated -> {out_path.name}")


# -----------------------------------------------------------------------------
# Main Operational Flow
# -----------------------------------------------------------------------------
def main():
    parser = argparse.ArgumentParser(description="Clean, parse, and graph robot data outputs.")
    parser.add_argument('run_name', nargs='?', help='Specific folder name of the run (e.g. run_2026-04-26_10-00-00)')
    parser.add_argument('--fps', type=int, default=2, help='Video Framerate (defaults to 2fps syncing with capture config)')
    args = parser.parse_args()

    # Create the global outputs directory if not exists
    OUTPUTS_DIR.mkdir(parents=True, exist_ok=True)

    # 1. Determine target execution run
    target_run = None
    if args.run_name:
        target_run = args.run_name
    else:
        # Auto-detect latest run from bags directory
        if BAGS_DIR.exists():
            runs = [d for d in BAGS_DIR.iterdir() if d.is_dir() and d.name.startswith("run_")]
            if runs:
                runs.sort(key=lambda x: x.name, reverse=True)
                target_run = runs[0].name
                
    if not target_run:
        print("[-] Could not find any target runs. No processing done.")
        sys.exit(1)
        
    print(f"=== Initializing Processing Sequence for Run: {target_run} ===")
    
    # Strip the purely 'run_' part to get the raw datetime for matching with images dir
    raw_timestamp = target_run.replace("run_", "")
    
    # Process Telemetry Bag
    bag_path = BAGS_DIR / target_run
    if bag_path.exists():
        df = parse_bag_to_dataframe(bag_path)
        if not df.empty:
            # 1. Full Plot
            plot_full_out = OUTPUTS_DIR / f"{target_run}_performance_plot_full.png"
            plot_data(df, plot_full_out)
            
            # 2. Cropped 120s Plot
            t_full = df['timestamp'] - df['timestamp'].iloc[0]
            df_120 = df[t_full <= 120.0].copy()
            if not df_120.empty:
                plot_120_out = OUTPUTS_DIR / f"{target_run}_performance_plot_120s.png"
                plot_data(df_120, plot_120_out)
    else:
        print(f"[-] Bag tracking folder missing: {bag_path}")

    # Process Images - Try exact match first, else use the latest
    img_path = IMAGES_DIR / raw_timestamp
    if not img_path.exists() and IMAGES_DIR.exists():
        img_runs = [d for d in IMAGES_DIR.iterdir() if d.is_dir()]
        if img_runs:
            img_runs.sort(key=lambda x: x.name, reverse=True)
            img_path = img_runs[0]
            print(f"[*] Exact image timestamp missing, using closest latest sequence: {img_path.name}")

    if img_path.exists():
        vid_debug_out = OUTPUTS_DIR / f"{target_run}_camera_debug.gif"
        vid_raw_out = OUTPUTS_DIR / f"{target_run}_camera_raw.gif"
        generate_gif(img_path, "debug", args.fps, vid_debug_out)
        generate_gif(img_path, "raw", args.fps, vid_raw_out)
    else:
        print(f"[-] Synchronized image sequence absent at: {IMAGES_DIR}")
        
    print("=== Processing Sequence Finished Successfully ===")


if __name__ == '__main__':
    main()

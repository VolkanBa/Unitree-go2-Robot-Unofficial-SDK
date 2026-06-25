#!/usr/bin/env python3
# ==============================================================================
# Point Cloud Viewer for Unitree Go2 PLY Scans
# ==============================================================================

import sys
import os
import open3d as o3d

def main():
    if len(sys.argv) < 2:
        # Auto-detect latest scan file in Scandaten directory
        script_dir = os.path.dirname(os.path.abspath(__file__))
        scan_dir = os.path.abspath(os.path.join(script_dir, "..", "Scandaten"))
        
        if os.path.exists(scan_dir):
            ply_files = [f for f in os.listdir(scan_dir) if f.endswith('.ply')]
            if ply_files:
                ply_files.sort()
                latest_file = os.path.join(scan_dir, ply_files[-1])
                print(f"No file specified. Auto-detecting latest scan: {latest_file}")
                filepath = latest_file
            else:
                print(f"Usage: python3 view_ply.py <path_to_ply_file>")
                print(f"Error: No .ply files found in {scan_dir}")
                sys.exit(1)
        else:
            print(f"Usage: python3 view_ply.py <path_to_ply_file>")
            sys.exit(1)
    else:
        filepath = sys.argv[1]

    if not os.path.exists(filepath):
        print(f"Error: File '{filepath}' does not exist.")
        sys.exit(1)

    print(f"Loading point cloud: {filepath}...")
    pcd = o3d.io.read_point_cloud(filepath)
    print(f"-> Point Cloud data loaded: {pcd}")

    print("\n==================================================")
    print(" Opening Interactive 3D Viewer Window")
    print("==================================================")
    print(" Mouse Controls:")
    print("  • Left Click + Drag : Rotate view")
    print("  • Right Click + Drag: Translate (Pan) view")
    print("  • Mouse Wheel       : Zoom in / out")
    print(" Keyboard Controls:")
    print("  • [H]               : Print help keys to terminal console")
    print("  • [Q] or [Esc]      : Close viewer window")
    print("==================================================\n")
    
    # Open visualizer
    o3d.visualization.draw_geometries(
        [pcd], 
        window_name=f"Unitree Go2 Point Cloud Visualizer - {os.path.basename(filepath)}",
        width=1024, 
        height=768
    )

if __name__ == "__main__":
    main()

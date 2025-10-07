#!/usr/bin/env python3
"""
Simple MAVLink Jitter Analyzer (no pandas dependency)
Quick analysis of recorded MAVLink timing data for game jitter detection
"""

import csv
import glob
import os
import argparse
from datetime import datetime

def analyze_csv_jitter(csv_file):
    """Analyze jitter from CSV file without pandas"""
    print(f"📁 Analyzing: {csv_file}")
    
    try:
        with open(csv_file, 'r') as f:
            reader = csv.DictReader(f)
            messages = list(reader)
    except Exception as e:
        print(f"❌ Error reading CSV: {e}")
        return

    if not messages:
        print("❌ No data found in CSV file")
        return

    print(f"📊 Loaded {len(messages)} messages")
    
    # Group messages by type
    message_groups = {}
    for msg in messages:
        msg_type = msg.get('message_name', 'UNKNOWN')
        if msg_type not in message_groups:
            message_groups[msg_type] = []
        message_groups[msg_type].append(msg)

    print("\n" + "=" * 60)
    print("🎯 MAVLINK JITTER ANALYSIS RESULTS")
    print("=" * 60)

    critical_issues = []
    moderate_issues = []
    
    # Analyze each message type
    for msg_type, msgs in message_groups.items():
        if len(msgs) < 2:
            continue
            
        print(f"\n📍 {msg_type} ({len(msgs)} messages):")
        
        # Extract timing data
        intervals = []
        jitter_values = []
        
        for msg in msgs:
            try:
                interval = float(msg.get('time_delta_ms', 0))
                jitter = float(msg.get('jitter_ms', 0))
                if interval > 0:
                    intervals.append(interval)
                if jitter > 0:
                    jitter_values.append(jitter)
            except (ValueError, TypeError):
                continue

        if not intervals:
            print(f"   ⚠️  No valid timing data")
            continue

        # Calculate statistics
        avg_interval = sum(intervals) / len(intervals)
        min_interval = min(intervals)
        max_interval = max(intervals)
        interval_jitter = max_interval - min_interval
        frequency = 1000.0 / avg_interval if avg_interval > 0 else 0

        # Calculate standard deviation manually
        variance = sum((x - avg_interval) ** 2 for x in intervals) / len(intervals)
        std_dev = variance ** 0.5

        print(f"   📊 Frequency: {frequency:.1f} Hz")
        print(f"   ⏱️  Avg Interval: {avg_interval:.1f}ms")
        print(f"   📈 Interval Range: {min_interval:.1f}ms - {max_interval:.1f}ms")
        print(f"   🎯 Jitter: {interval_jitter:.1f}ms")
        print(f"   📏 Std Dev: {std_dev:.1f}ms")

        # Assess jitter severity and impact on game
        if interval_jitter > 100:
            severity = "🔴 CRITICAL"
            impact = "Vehicle teleporting/major stuttering"
            critical_issues.append(f"{msg_type}: {interval_jitter:.1f}ms jitter")
        elif interval_jitter > 50:
            severity = "🟠 HIGH" 
            impact = "Noticeable vehicle stuttering"
            moderate_issues.append(f"{msg_type}: {interval_jitter:.1f}ms jitter")
        elif interval_jitter > 20:
            severity = "🟡 MODERATE"
            impact = "Minor movement irregularities"
            moderate_issues.append(f"{msg_type}: {interval_jitter:.1f}ms jitter")
        else:
            severity = "✅ GOOD"
            impact = "Smooth movement"

        print(f"   🚨 Severity: {severity}")
        print(f"   🎮 Game Impact: {impact}")

        # Check frequency expectations
        expected_frequencies = {
            'ATTITUDE': 50.0,           # Should be 50Hz for smooth rotation
            'GLOBAL_POSITION_INT': 10.0, # 10Hz is typical for position
            'LOCAL_POSITION_NED': 30.0,  # 30Hz for local position
            'VFR_HUD': 10.0,            # 10Hz for HUD data
            'GPS_RAW_INT': 5.0          # 5Hz for raw GPS
        }
        
        expected = expected_frequencies.get(msg_type, 0)
        if expected > 0:
            deviation = abs(frequency - expected) / expected * 100
            print(f"   📊 Expected: {expected:.1f}Hz, Deviation: {deviation:.0f}%")
            if deviation > 30:
                print(f"   ⚠️  Frequency deviation may affect game performance")

    # Overall assessment
    print(f"\n🎮 GAME PERFORMANCE IMPACT ANALYSIS:")
    print("=" * 40)
    
    if critical_issues:
        print(f"🔴 CRITICAL JITTER ISSUES ({len(critical_issues)}):")
        for issue in critical_issues:
            print(f"   ❌ {issue}")
        print(f"   🎮 Impact: Major vehicle movement problems, teleporting, severe stuttering")
        print(f"   🔧 Fix: Check network connection, increase buffering, reduce update rates")
        
    if moderate_issues:
        print(f"🟠 MODERATE JITTER ISSUES ({len(moderate_issues)}):")
        for issue in moderate_issues:
            print(f"   ⚠️  {issue}")
        print(f"   🎮 Impact: Noticeable movement irregularities, camera stuttering")
        print(f"   🔧 Fix: Implement movement smoothing, increase interpolation buffers")
        
    if not critical_issues and not moderate_issues:
        print(f"✅ MAVLink timing appears suitable for smooth game performance")
        print(f"🎯 If experiencing jitter, check game-side processing:")
        print(f"   • Camera update rates (should be ≤30Hz)")
        print(f"   • Movement component buffering")  
        print(f"   • Cesium coordinate transformation caching")

    # Recommendations
    print(f"\n💡 JITTER REDUCTION RECOMMENDATIONS:")
    print("=" * 40)
    
    # Calculate overall stats
    all_intervals = []
    for msgs in message_groups.values():
        for msg in msgs:
            try:
                interval = float(msg.get('time_delta_ms', 0))
                if interval > 0:
                    all_intervals.append(interval)
            except:
                continue

    if all_intervals:
        overall_jitter = max(all_intervals) - min(all_intervals)
        avg_all = sum(all_intervals) / len(all_intervals)
        
        print(f"📊 Overall Message Stats:")
        print(f"   Average interval: {avg_all:.1f}ms")
        print(f"   Overall jitter: {overall_jitter:.1f}ms")
        
        if overall_jitter > 100:
            print(f"🔧 URGENT FIXES NEEDED:")
            print(f"   1. Check SITL connection stability") 
            print(f"   2. Increase movement buffering (60+ samples)")
            print(f"   3. Add position validation/smoothing")
            print(f"   4. Reduce game update frequencies to 30Hz")
        elif overall_jitter > 50:
            print(f"🔧 PERFORMANCE IMPROVEMENTS:")
            print(f"   1. Implement movement interpolation buffering")
            print(f"   2. Add camera update throttling (30Hz max)")
            print(f"   3. Cache expensive coordinate transformations")
        else:
            print(f"✅ MAVLink timing is good - focus on game-side optimizations")

def find_latest_csv():
    """Find the latest jitter analysis CSV file"""
    jitter_files = glob.glob("mavlink_jitter_analysis_*.csv")
    if jitter_files:
        return max(jitter_files, key=os.path.getctime)
    return None

def main():
    parser = argparse.ArgumentParser(description='Simple MAVLink jitter analyzer')
    parser.add_argument('csv_file', nargs='?', help='CSV file to analyze (default: latest)')
    
    args = parser.parse_args()
    
    csv_file = args.csv_file
    if not csv_file:
        csv_file = find_latest_csv()
        if not csv_file:
            print("❌ No jitter analysis CSV files found")
            print("💡 Run the recorder first: python mavlink_jitter_recorder.py")
            return
        print(f"🔍 Auto-detected latest file: {csv_file}")

    if not os.path.exists(csv_file):
        print(f"❌ File not found: {csv_file}")
        return

    analyze_csv_jitter(csv_file)

if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""
MAVLink Jitter Analyzer
Processes recorded MAVLink data to identify jitter and timing issues affecting game smoothness
"""

import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
import argparse
import glob
import os
from datetime import datetime

class MAVLinkJitterAnalyzer:
    def __init__(self, csv_file: str):
        self.csv_file = csv_file
        self.df = None
        self.load_data()

    def load_data(self):
        """Load CSV data for analysis"""
        try:
            self.df = pd.read_csv(self.csv_file)
            print(f"📁 Loaded {len(self.df)} messages from {self.csv_file}")
        except Exception as e:
            print(f"❌ Error loading CSV: {e}")
            return False
        return True

    def analyze_jitter(self):
        """Comprehensive jitter analysis"""
        if self.df is None:
            return

        print("\n" + "=" * 60)
        print("🎯 MAVLink JITTER ANALYSIS")
        print("=" * 60)

        # Overall statistics
        total_messages = len(self.df)
        duration = self.df['time_since_start_ms'].max() / 1000.0  # Convert to seconds
        
        print(f"📊 RECORDING SUMMARY:")
        print(f"   Total Messages: {total_messages}")
        print(f"   Duration: {duration:.1f} seconds")
        print(f"   Average Rate: {total_messages/duration:.1f} msg/s")

        # Analyze by message type
        message_types = self.df['message_name'].unique()
        print(f"\n📈 MESSAGE TYPE ANALYSIS:")
        
        jitter_issues = []
        frequency_issues = []
        
        for msg_type in message_types:
            if pd.isna(msg_type):
                continue
                
            msg_data = self.df[self.df['message_name'] == msg_type]
            if len(msg_data) < 2:
                continue

            # Calculate timing statistics
            intervals = msg_data['time_delta_ms'].dropna()
            if len(intervals) == 0:
                continue

            avg_interval = intervals.mean()
            std_interval = intervals.std()
            min_interval = intervals.min()
            max_interval = intervals.max()
            jitter = max_interval - min_interval
            frequency = 1000.0 / avg_interval if avg_interval > 0 else 0

            print(f"\n   📍 {msg_type} ({len(msg_data)} messages):")
            print(f"      Frequency: {frequency:.1f} Hz")
            print(f"      Avg Interval: {avg_interval:.1f}ms")
            print(f"      Jitter: {jitter:.1f}ms (min: {min_interval:.1f}ms, max: {max_interval:.1f}ms)")
            print(f"      Std Dev: {std_interval:.1f}ms")

            # Assess jitter severity
            if jitter > 100:  # >100ms jitter is severe
                severity = "🔴 CRITICAL"
                jitter_issues.append(f"{msg_type}: {jitter:.1f}ms jitter")
            elif jitter > 50:  # >50ms is problematic
                severity = "🟠 HIGH"
                jitter_issues.append(f"{msg_type}: {jitter:.1f}ms jitter")
            elif jitter > 20:  # >20ms may cause issues
                severity = "🟡 MODERATE" 
            else:
                severity = "✅ GOOD"

            print(f"      Jitter Level: {severity}")

            # Check frequency consistency
            expected_frequencies = {
                'ATTITUDE': 50.0,
                'GLOBAL_POSITION_INT': 10.0,
                'LOCAL_POSITION_NED': 30.0,
                'VFR_HUD': 10.0,
                'GPS_RAW_INT': 5.0
            }
            
            expected_freq = expected_frequencies.get(msg_type, 0)
            if expected_freq > 0:
                freq_deviation = abs(frequency - expected_freq) / expected_freq * 100
                if freq_deviation > 20:  # >20% deviation
                    frequency_issues.append(f"{msg_type}: {frequency:.1f}Hz vs expected {expected_freq:.1f}Hz ({freq_deviation:.0f}% deviation)")
                    print(f"      ⚠️  Frequency deviation: {freq_deviation:.0f}% from expected {expected_freq:.1f}Hz")

        # Print issues summary
        print(f"\n🚨 JITTER ISSUES DETECTED:")
        if jitter_issues:
            for issue in jitter_issues:
                print(f"   ❌ {issue}")
        else:
            print(f"   ✅ No significant jitter issues detected")

        print(f"\n📊 FREQUENCY ISSUES DETECTED:")
        if frequency_issues:
            for issue in frequency_issues:
                print(f"   ❌ {issue}")
        else:
            print(f"   ✅ Message frequencies are within expected ranges")

        # Game impact analysis
        self._analyze_game_impact()

    def _analyze_game_impact(self):
        """Analyze potential impact on game smoothness"""
        print(f"\n🎮 GAME IMPACT ANALYSIS:")
        
        # Focus on attitude and position messages (most critical for smooth movement)
        attitude_data = self.df[self.df['message_name'] == 'ATTITUDE']
        position_data = self.df[self.df['message_name'] == 'GLOBAL_POSITION_INT']
        
        impacts = []
        
        # Attitude message analysis
        if len(attitude_data) > 1:
            attitude_intervals = attitude_data['time_delta_ms'].dropna()
            attitude_jitter = attitude_intervals.max() - attitude_intervals.min()
            attitude_freq = 1000.0 / attitude_intervals.mean() if attitude_intervals.mean() > 0 else 0
            
            if attitude_jitter > 50:
                impacts.append(f"🎭 Attitude jitter ({attitude_jitter:.1f}ms) may cause jerky vehicle rotation")
            if attitude_freq < 30:
                impacts.append(f"🎭 Low attitude frequency ({attitude_freq:.1f}Hz) may cause choppy rotation updates")

        # Position message analysis  
        if len(position_data) > 1:
            position_intervals = position_data['time_delta_ms'].dropna()
            position_jitter = position_intervals.max() - position_intervals.min()
            position_freq = 1000.0 / position_intervals.mean() if position_intervals.mean() > 0 else 0
            
            if position_jitter > 100:
                impacts.append(f"📍 Position jitter ({position_jitter:.1f}ms) may cause vehicle teleporting/stuttering")
            if position_freq < 5:
                impacts.append(f"📍 Low position frequency ({position_freq:.1f}Hz) may cause laggy movement")

        # Overall message flow analysis
        all_nav_data = self.df[self.df['message_id'].isin([30, 33, 32, 74])]  # ATT, GPS, LOCAL_POS, VFR_HUD
        if len(all_nav_data) > 1:
            total_intervals = all_nav_data['time_delta_ms'].dropna()
            overall_jitter = total_intervals.max() - total_intervals.min()
            
            if overall_jitter > 200:
                impacts.append(f"⚠️  Overall NAV jitter ({overall_jitter:.1f}ms) indicates serious timing problems")

        # Print impact assessment
        if impacts:
            print(f"   🚨 POTENTIAL GAME IMPACTS:")
            for impact in impacts:
                print(f"      {impact}")
        else:
            print(f"   ✅ MAVLink timing should not significantly impact game smoothness")

        # Recommendations
        print(f"\n💡 RECOMMENDATIONS:")
        if len(impacts) > 0:
            print(f"   🔧 High jitter detected - check these areas:")
            print(f"      • Network connection stability between SITL and game")
            print(f"      • Vehicle movement component buffering/interpolation settings")
            print(f"      • Camera update throttling (should be 30Hz max)")
            print(f"      • System performance during recording (CPU/memory pressure)")
        else:
            print(f"   ✅ MAVLink timing looks good for smooth game performance")
            print(f"   🎯 If still experiencing jitter, check:")
            print(f"      • Game-side movement interpolation")
            print(f"      • Camera update frequency") 
            print(f"      • Cesium coordinate transformation caching")

    def create_jitter_plots(self, output_dir: str = "."):
        """Create visualization plots for jitter analysis"""
        if self.df is None:
            return

        print(f"\n📊 Creating jitter visualization plots...")

        # Create output directory if needed
        os.makedirs(output_dir, exist_ok=True)
        
        # Plot 1: Message intervals over time
        plt.figure(figsize=(12, 8))
        
        message_types = ['ATTITUDE', 'GLOBAL_POSITION_INT', 'LOCAL_POSITION_NED']
        colors = ['red', 'blue', 'green']
        
        for i, msg_type in enumerate(message_types):
            msg_data = self.df[self.df['message_name'] == msg_type]
            if len(msg_data) > 1:
                plt.subplot(3, 1, i+1)
                plt.plot(msg_data['time_since_start_ms']/1000, msg_data['time_delta_ms'], 
                        color=colors[i], alpha=0.7, linewidth=1)
                plt.title(f'{msg_type} - Message Intervals Over Time')
                plt.xlabel('Time (seconds)')
                plt.ylabel('Interval (ms)')
                plt.grid(True, alpha=0.3)
                
                # Add jitter threshold lines
                mean_interval = msg_data['time_delta_ms'].dropna().mean()
                plt.axhline(y=mean_interval, color=colors[i], linestyle='--', alpha=0.5, label=f'Average ({mean_interval:.1f}ms)')
                plt.axhline(y=mean_interval + 20, color='orange', linestyle=':', alpha=0.7, label='Jitter threshold (+20ms)')
                plt.axhline(y=mean_interval - 20, color='orange', linestyle=':', alpha=0.7)
                plt.legend()

        plt.tight_layout()
        plot_file = os.path.join(output_dir, f"mavlink_jitter_timeline_{datetime.now().strftime('%Y%m%d_%H%M%S')}.png")
        plt.savefig(plot_file, dpi=300, bbox_inches='tight')
        print(f"   💾 Saved timeline plot: {plot_file}")
        
        # Plot 2: Jitter distribution histogram
        plt.figure(figsize=(10, 6))
        
        all_nav_data = self.df[self.df['message_id'].isin([30, 33, 32, 74])]
        jitter_values = all_nav_data['jitter_ms'].dropna()
        
        if len(jitter_values) > 0:
            plt.hist(jitter_values, bins=50, alpha=0.7, color='skyblue', edgecolor='black')
            plt.axvline(x=20, color='orange', linestyle='--', label='Moderate jitter threshold (20ms)')
            plt.axvline(x=50, color='red', linestyle='--', label='High jitter threshold (50ms)')
            plt.title('MAVLink Jitter Distribution')
            plt.xlabel('Jitter (ms)')
            plt.ylabel('Message Count')
            plt.legend()
            plt.grid(True, alpha=0.3)
            
            dist_file = os.path.join(output_dir, f"mavlink_jitter_distribution_{datetime.now().strftime('%Y%m%d_%H%M%S')}.png")
            plt.savefig(dist_file, dpi=300, bbox_inches='tight')
            print(f"   💾 Saved distribution plot: {dist_file}")

        plt.close('all')  # Close all plots to free memory

def main():
    parser = argparse.ArgumentParser(description='Analyze MAVLink jitter data for game performance')
    parser.add_argument('csv_file', nargs='?', help='CSV file to analyze (default: latest jitter analysis file)')
    parser.add_argument('-p', '--plots', action='store_true', help='Create visualization plots')
    parser.add_argument('-o', '--output-dir', default='.', help='Output directory for plots')
    
    args = parser.parse_args()
    
    # Find CSV file to analyze
    csv_file = args.csv_file
    if not csv_file:
        # Find latest jitter analysis file
        jitter_files = glob.glob("mavlink_jitter_analysis_*.csv")
        if jitter_files:
            csv_file = max(jitter_files, key=os.path.getctime)  # Most recent
            print(f"🔍 Auto-detected latest file: {csv_file}")
        else:
            print("❌ No jitter analysis CSV files found")
            print("💡 Run the recorder first: python mavlink_jitter_recorder.py")
            return

    if not os.path.exists(csv_file):
        print(f"❌ File not found: {csv_file}")
        return

    # Analyze the data
    analyzer = MAVLinkJitterAnalyzer(csv_file)
    analyzer.analyze_jitter()
    
    if args.plots:
        try:
            analyzer.create_jitter_plots(args.output_dir)
        except ImportError:
            print("📊 Matplotlib not available - install with: pip install matplotlib pandas")
        except Exception as e:
            print(f"📊 Plot creation failed: {e}")

if __name__ == "__main__":
    main()

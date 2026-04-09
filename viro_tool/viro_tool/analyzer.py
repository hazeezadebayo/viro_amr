#!/usr/bin/env python3
import sys
import subprocess
import re

class AnomaliesDetector:
    def __init__(self, container_name="viro_amr_container"):
        self.container_name = container_name
        self.anomaly_keywords = [
            "ERROR", "FATAL", "Failed", "Caught exception", 
            "not initialized", "Extrapolation Error", "critical"
        ]

    def get_logs(self, num_lines=None):
        try:
            # Try to get logs from docker
            cmd = ["docker", "logs", self.container_name]
            result = subprocess.run(
                cmd, capture_output=True, text=True, check=True
            )
            lines = result.stdout.splitlines()
            if num_lines:
                return lines[-num_lines:]
            return lines
        except subprocess.CalledProcessError:
            print(f"\033[91mError: Could not access logs for container '{self.container_name}'.\033[0m")
            print(f"Make sure the container is running: docker ps")
            return []
        except FileNotFoundError:
            print("\033[91mError: 'docker' command not found.\033[0m")
            print("This tool should be run on the HOST machine where docker is installed.")
            return []

    def analyze_node(self, node_name, num_lines=None):
        print(f"\n\033[1;94m[ VIRO ANOMALY DETECTOR ]\033[0m")
        print(f"\033[94m>>> Target Node: [{node_name}] <<<\033[0m")
        
        logs = self.get_logs(num_lines)
        if not logs:
            return
        
        # Pattern to match node name or component name in brackets [node_name] or [component]
        node_pattern = re.compile(rf"\[[^\]]*{node_name}[^\]]*\]", re.IGNORECASE)
        anomalies = []
        
        node_logs_count = 0
        for line in logs:
            if node_pattern.search(line):
                node_logs_count += 1
                if any(kw.lower() in line.lower() for kw in self.anomaly_keywords):
                    anomalies.append(line.strip())

        print(f"Total lines scanned for this node: {node_logs_count}")
        
        if node_logs_count == 0:
            print(f"\033[93m[!] No log entries found for node '{node_name}'.\033[0m")
            print(f"Possible reasons:\n  - Node hasn't started yet.\n  - Node name is misspelled.\n  - Container logs don't include this node output.")
            return

        if not anomalies:
            print("\033[1;92m[✓] SUCCESS: No anomalies detected for this node.\033[0m")
        else:
            print(f"\033[1;91m[!] CRITICAL: Found {len(anomalies)} anomalies:\033[0m")
            print("-" * 60)
            for anomaly in anomalies:
                # Highlight keywords in results
                highlighted = anomaly
                for kw in self.anomaly_keywords:
                    highlighted = re.sub(f"({kw})", r"\033[1;41;97m \1 \033[0m", highlighted, flags=re.IGNORECASE)
                print(f"  {highlighted}")
            print("-" * 60)
        print("\n")

def main():
    if len(sys.argv) < 2:
        print("Usage: ros2 run viro_tool analyze_node <node_name> [num_lines]")
        sys.exit(1)

    node_name = sys.argv[1]
    num_lines = int(sys.argv[2]) if len(sys.argv) > 2 else None
    detector = AnomaliesDetector()
    detector.analyze_node(node_name, num_lines)

if __name__ == "__main__":
    main()

#!/bin/bash
# Metrolla Multi-LiDAR Networking Optimization Utility
# This script configures the network interface for high-bandwidth LiDAR ingestion.

set -e

IFACE=$1
MTU=${2:-9000}

if [ -z "$IFACE" ]; then
    echo "Usage: sudo $0 <interface_name> [mtu_value]"
    echo "Example: sudo $0 eth0 9000"
    exit 1
fi

echo "Configuring interface $IFACE with MTU $MTU..."

# Check if interface exists
if ! ip link show "$IFACE" > /dev/null 2>&1; then
    echo "Error: Interface $IFACE not found."
    exit 1
fi

# Set MTU
sudo ip link set dev "$IFACE" mtu "$MTU"

# Increase socket buffer sizes for high-bandwidth UDP (standard for 120MB/s+ sensors)
echo "Optimizing kernel socket buffers..."
sudo sysctl -w net.core.rmem_max=33554432
sudo sysctl -w net.core.rmem_default=33554432
sudo sysctl -w net.core.netdev_max_backlog=2000

echo "Configuration complete."
ip link show "$IFACE" | grep mtu

#!/bin/bash
# =========================================================
# Management helper for ascend.service
# =========================================================

ACTION="$1"

if [ -z "$ACTION" ]; then
    echo "Usage: ./manage_service.sh [start | stop | restart | status | logs | disable]"
    echo ""
    echo "Commands:"
    echo "  start    - Start the ASCEND background service"
    echo "  stop     - Stop the ASCEND background service immediately"
    echo "  restart  - Restart the ASCEND background service"
    echo "  status   - Check if the service is active/running"
    echo "  logs     - Follow live terminal output/logs from the service"
    echo "  disable  - Stop the service and prevent it from running automatically on boot"
    exit 0
fi

case "$ACTION" in
    start)
        echo "[*] Starting ascend.service..."
        sudo systemctl start ascend.service
        echo "[+] Service started."
        ;;
    stop)
        echo "[*] Stopping ascend.service..."
        sudo systemctl stop ascend.service
        sudo killall -9 python3 mavlink2rest gst-launch-1.0 2>/dev/null || true
        echo "[+] Service stopped cleanly."
        ;;
    restart)
        echo "[*] Restarting ascend.service..."
        sudo systemctl restart ascend.service
        echo "[+] Service restarted."
        ;;
    status)
        sudo systemctl status ascend.service
        ;;
    logs)
        echo "[*] Following live logs (Press Ctrl+C to exit)..."
        sudo journalctl -u ascend.service -f --no-tail
        ;;
    disable)
        echo "[*] Stopping and disabling ascend.service from auto-starting on boot..."
        sudo systemctl stop ascend.service
        sudo systemctl disable ascend.service
        echo "[+] Service disabled. It will no longer start on boot."
        ;;
    *)
        echo "Unknown command: $ACTION"
        echo "Usage: ./manage_service.sh [start | stop | restart | status | logs | disable]"
        exit 1
        ;;
esac

#!/bin/bash
# serve the web GUI on this laptop: http://localhost:8080/?api=http://192.168.200.42:8088
cd "$(dirname "$0")/../web" && exec /usr/bin/python3 -m http.server "${1:-8080}"

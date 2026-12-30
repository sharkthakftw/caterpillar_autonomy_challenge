clear
mediamtx backend/mediamtx.yml &
python backend/backend.py --rover-ip 192.168.0.104 &
python -m http.server 8000 -d frontend &
trap 'kill $(jobs -p)' EXIT
sleep 1
xdg-open http://localhost:8000
wait

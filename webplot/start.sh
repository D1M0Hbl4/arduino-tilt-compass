#!/usr/bin/env bash
# Запуск визуализации. Порт можно указать аргументом: ./start.sh /dev/ttyUSB0
cd "$(dirname "$0")" || exit 1

PORT="$1"
if [ -z "$PORT" ]; then
  for p in /dev/ttyUSB* /dev/ttyACM*; do
    [ -e "$p" ] && PORT="$p" && break
  done
fi

if [ -z "$PORT" ]; then
  echo "Плата не найдена: нет /dev/ttyUSB* или /dev/ttyACM*."
  echo "Подключите плату или укажите порт вручную: ./start.sh /dev/ttyUSB0"
  exit 1
fi

if ! command -v python3 >/dev/null; then
  echo "Не найден python3. Установите Python 3."
  exit 1
fi

echo "Порт: $PORT"
echo "Откройте в браузере: http://127.0.0.1:8000"
echo
exec python3 serve.py --port "$PORT"

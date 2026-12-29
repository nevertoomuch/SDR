# SDR

Производственная практика «SDR», 2026–2027 учебный год.

Фадеев Е. А., 3 курс, группа ИКС-431.

Приём и передача сигналов BPSK и QPSK на ADALM-Pluto. Программа также работает без плат в режиме симуляции.

## Структура репозитория

- [reports](reports) — отчёты за 15 недель практики.
- [project](project) — исходный код и скрипт сборки.
- [libs](libs) — подмодули библиотек для работы с SDR.

## Установка и сборка

    sudo apt install git build-essential cmake libsoapysdr-dev libglfw3-dev libgl-dev fonts-dejavu-core
    git clone https://github.com/nevertoomuch/SDR.git
    cd SDR
    sh project/run.sh
    cd project/build

## Запуск

- `./main` — симуляция приёма и передачи.
- `./main --e2e-demo` — передача текста и файлов в симуляции.
- `./main rx` и `./main tx` — приём и передача на платах с драйвером SoapyPlutoSDR.

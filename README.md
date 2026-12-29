# Приёмопередатчик на базе ADALM-Pluto SDR

Производственная практика по цифровой радиосвязи, осенний семестр 2026 года. Фадеев Е. А., группа ИКС-431.

[Отчёты за 15 недель](reports/README.md) · [Исходный код](project) · [Первые опыты с двумя платами](project/practice3-4-5)

Программа на C++17 формирует и принимает сигналы BPSK и QPSK. В графическом интерфейсе можно изучить форму сигнала, созвездие и спектрограмму, включить синхронизацию по Гарднеру, оценку частотного сдвига по БПФ и петлю Костаса. В режиме E2E передаются текст и файлы с проверкой CRC32.

![Приём BPSK в модели канала](images/week-10-1.png)

## Сборка и запуск без плат

В Ubuntu установите зависимости и соберите программу. При первой сборке CMake загрузит ImGui 1.89.9 и ImPlot 0.16 с GitHub.

```bash
sudo apt install git build-essential cmake libglfw3-dev libgl-dev fonts-dejavu-core
git clone https://github.com/nevertoomuch/SDR.git
cd SDR
sh project/run.sh -DSDR_HARDWARE=OFF
cd project/build
./main
```

По умолчанию запускается модель канала. Выберите **RX** или **TX**, модуляцию и источник данных. В режиме **tx_bits.h** передаются 120 бит строки `PRIVET_SDR_2026`. Для передачи произвольного сообщения выберите **Текст**. Вкладка **Синхронизация** показывает положение строба, ошибку детектора и частотные поправки.

Для передачи файла нажмите **E2E** или запустите `./main --e2e-demo`. Укажите входной файл и новое имя для сохранения результата. Ограничение размера файла составляет 16 МиБ.

## Консольный режим

Сборка из корня репозитория и проверка сквозной передачи файла через модель канала:

```bash
sh project/run.sh -DSDR_GUI=OFF -DSDR_HARDWARE=OFF
cd project/build
./main --loopback ../tx_bits.h received.h
cmp ../tx_bits.h received.h
```

Для возврата к графической версии добавьте `-DSDR_GUI=ON` при следующей сборке. Команда `./main --offline rx_recv.pcm qpsk --pattern` декодирует запись QPSK с проверочной последовательностью. Команда `./main --offline rxdata.pcm` выгружает символьные отсчёты в `symbols.txt`. Формат входного файла — чередующиеся 16-разрядные знаковые I и Q, 1 млн комплексных отсчётов в секунду.

## Работа с ADALM-Pluto

Для аппаратного режима нужны SoapySDR и установленный драйвер SoapyPlutoSDR с libiio. Исходники библиотек подключены как подмодули в [libs](libs). Их можно получить командой `git submodule update --init --recursive`.

```bash
sudo apt install libsoapysdr-dev soapysdr-tools
SoapySDRUtil --find="driver=plutosdr"
sh project/run.sh -DSDR_GUI=ON -DSDR_HARDWARE=ON
cd project/build
```

На компьютере приёмника запустите `./main rx`, на компьютере передатчика — `./main tx`. Выберите одинаковые частоту, модуляцию и источник данных, затем подключите платы на вкладке **SDR**. Для передачи файлов между устройствами используйте `./main --e2e`.

## Структура программы

| Файлы | Назначение |
|---|---|
| [main.cpp](project/main.cpp) | Параметры запуска и выбор режима |
| [radio.cpp](project/radio.cpp) | Потоки TX/RX через SoapySDR и чтение PCM |
| [modem.cpp](project/modem.cpp), [tx_bits.h](project/tx_bits.h) | Формирование кадров, код Баркера, модуляция, синхронизация и декодирование |
| [dsp.cpp](project/dsp.cpp) | БПФ и извлечение символов из записи |
| [simulation.cpp](project/simulation.cpp) | Модель канала с шумом и частотным сдвигом |
| [transfer.cpp](project/transfer.cpp) | Пакетная передача и восстановление данных |
| [monitor.cpp](project/monitor.cpp), [dashboard.cpp](project/dashboard.cpp), [ui.hpp](project/ui.hpp) | Подготовка данных, графики и управление |
| [plots.py](project/plots.py) | Анализ записей ранних опытов с помощью NumPy и Matplotlib |

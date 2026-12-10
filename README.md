# encoderless-skid-steer-models

Код і дані до статті:

> Остроушко Б. П., Волошин С. М. **Моделювання і керування рухом платформи з бортовим поворотом без енкодерів за даними гіроскопа та LiDAR.** *Information Technologies in Economics and Environmental Sciences* (НУБіП України), 2026 (подано).

Code and data for: *Motion modeling and control of a skid-steer platform without wheel encoders using gyroscope and LiDAR data* (B. Ostroushko, S. Voloshyn, National University of Life and Environmental Sciences of Ukraine).

## Платформа

Waveshare WAVE ROVER (4WD, бортовий поворот, без колісних енкодерів), контролер ESP32 з IMU QMI8658C, Raspberry Pi 5 (Raspberry Pi OS, Python 3.13), лідар Slamtec RPLIDAR C1. Досліди проведено 25.11–10.12.2026 на паркеті та керамічній плитці.

## Структура

| Тека | Вміст |
|---|---|
| `code/` | Програма ровера: тести (`rover_tests.py`), керування і LiDAR-одометрія (`rover_drive.py`), ідентифікація і навчання моделей (`rover_learn.py`), аналіз (`rover_analysis.py`), зведення для статті (`rover_paper.py`), вебінтерфейс (`rover_web.py`), опис тестів (`README_TEST.md`) |
| `data/runs/` | Сирі дані всіх прогонів (≈336 МБ) — **не зберігаються в репозиторії, а викладені як архів у релізі** (див. нижче): `wave_rover_test_*` — тести (Б, В, Г, Ж, З, ідентифікація), `learn_*` — навчальні епізоди і моделі, `freedrive_*`, `map_*`, `research_*`, `paper_*` |
| `analysis/` | Скрипти статистики й рисунків статті |
| `figures/` | Рисунки 1–4 статті (300 dpi) |

## Дані

Архів `encoderless-skid-steer-data-v1.0.zip` завантажується зі сторінки релізу:
https://github.com/bohdan-ostroushko/encoderless-skid-steer-models/releases/tag/v1.0

Його треба розпакувати в корінь репозиторію, щоб з'явилася тека `data/runs/`.

Кожен прогін у `data/runs/<ім'я>/` містить: `run_meta.json` (налаштування, версія ПЗ, покриття), `summary.json` (підсумки тестів), `events.jsonl` (події), `dataset_50hz.csv` (стан, команди, гіроскоп), `lidar_scans.jsonl.gz` (скани лідара), `serial.jsonl.gz` (обмін з ESP32), `report.md`, а також `code/` — копію програми, якою виконано прогін. Теки `learn_*` містять `samples_10hz.csv` (епізоди з поділом train/test), `models.json` (параметри навчених моделей) і `summary.json`. Порожні файли `*.zip` поруч із теками — маркери завершених прогонів, за якими `rover_paper.scan()` відбирає дані; їх не слід видаляти.

З метаданих видалено назви Wi-Fi-мереж і локальні IP-адреси.

## Відтворення результатів статті

```bash
pip install numpy scipy matplotlib pillow
# розпакуйте архів даних з релізу в корінь репозиторію (тека data/runs)
cd analysis/stats
```

| Результат у статті | Скрипт (запускати з `analysis/stats`, якщо не вказано інше) |
|---|---|
| Табл. 3, рис. 2: утримання курсу, аналіз на рівні прогонів, бутстреп | `stats2.py` |
| Тести В, Г, Ж: порівняння і поправка Холма | `collect.py` → `calls.json`, далі `stats.py`, `stats3.py` |
| Табл. 5: рух до точки | `stats3.py` |
| Табл. 4, рис. 3: прогноз на фіксованих тестових епізодах | `paired2.py` → `paired2.pkl`, далі `paired3.py` |
| Кінематична модель у прогнозі, чутливість до валідаційних епізодів | `v3a.py` → `v3a.pkl`, далі `v3b.py` |
| Перевірка з виключенням прогону (leave-one-run-out) | `loro.py` → `loro.pkl`, далі `loro_sum.py` |
| Бічне ковзання, чутливість *k*Δ і *c*, час планування | `extra_checks.py` |
| Рис. 1–3 | `cd analysis && python figs3.py` |
| Рис. 4 (траєкторії за сканами лідара) | `cd analysis/traj && python traj.py && python fig4.py` |

Проміжні файли (`*.pkl`, `*.json`) уже збережено, тому кожен підсумковий скрипт можна запускати окремо. `loro.py` перенавчає всі моделі (кілька хвилин).

Параметри моделі (табл. 2) і похибки ідентифікації містяться у `summary.json` і `report.md` відповідних прогонів ідентифікації (`wave_rover_test_*` з режимом `full`/`quick` у `run_meta.json`).

## Ліцензії

- Код (`code/`, `analysis/`) — MIT License (див. `LICENSE`).
- Дані (`data/`) і рисунки (`figures/`) — [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). У разі використання посилайтеся на статтю.

## Контакти

Остроушко Богдан Павлович — b.ostroushko@nubip.edu.ua, ORCID [0009-0003-0849-8990](https://orcid.org/0009-0003-0849-8990)
Волошин Семен Михайлович — voloshyn@nubip.edu.ua, ORCID [0000-0002-8033-3985](https://orcid.org/0000-0002-8033-3985)
Кафедра комп'ютерних систем, мереж та кібербезпеки, НУБіП України

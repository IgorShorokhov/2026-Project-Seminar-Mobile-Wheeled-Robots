# Практическая работа 5. Одновременная локализация и картирование (SLAM)

**ФИО:** Шорохов Игорь Дмитриевич  
**Группа:** БПИРС261  
**Вариант:** 18

## Что сделано

Пакет `practice_webots_slam` построен на примере `example_webots_slam`:

- Сцена `12 x 12` м и цифры «1» и «8» перенесены из practice-04. В `protos/Eight.proto` добавил выемки по бокам в средней части, чтобы контур не был прямоугольником, и пересчитал  карту `maps/my_world.pgm` скриптом `tools/make_map.py`, также с прошлой практики
- Сделаны 3 мира с разным шумом энкодеров (`encoderNoise` у `DEF TURTLEBOT`, как в practice-03): `my_world_0.wbt` (`0`), `my_world_0_02.wbt` (`0.02`), `my_world_0_1.wbt` (`0.1`)
- Изменен launch файл по требованиям в лабе
- Добавлен второй конфиг `config/slam_toolbox_tuned.yaml` для 4-го эксперимента
- В `analysis/analysis.ipynb` сделан разбор 4 багов: графики ошибок, `ATE_RMSE`, ошибки замыкания, сравнение карт (`Coverage`, `IoU`)

## Запись ros2 bag

В папку `bags/<run_name>` пишутся `/tf`, `/tf_static`, `/odom`, `/map` и `/clock`.  
Сами записи в репозиторий не добавил (папка `bags/` в `.gitignore`, т.к. 4-й запуск весит 195 МБ и не проходит по лимиту GitHub).

## Параметры SLAM

Первые 3 запуска идут на стандартном `config/slam_toolbox_params.yaml`. Для 4-го сделан `config/slam_toolbox_tuned.yaml`, там изменены:

- `map_update_interval`: `5.0 -> 2.0` (чаще обновляется карта)
- `minimum_travel_distance`: `0.5 -> 0.3` и `minimum_travel_heading`: `0.5 -> 0.2` (чаще добавляются узлы в граф)
- `loop_match_maximum_variance_coarse`: `3.0 -> 2.0`, `loop_match_minimum_response_coarse`: `0.35 -> 0.65`, `loop_match_minimum_response_fine`: `0.45 -> 0.70` (строже пороги замыкания петель, чтобы убрать ложные скачки)
- `distance_variance_penalty`: `0.5 -> 2.0`, `angle_variance_penalty`: `1.0 -> 3.0`, `coarse_search_angle_offset`: `0.349 -> 0.1` (сильнее доверяем одометрии и не даем scan matcher'у сильно крутить угол)

## Сборка

В терминале контейнера:

```zsh
cd ~/practices_ws
colcon build --symlink-install --packages-select practice_webots_slam
source install/setup.zsh
```

## Запуск

В терминале контейнера:

```zsh
ros2 launch practice_webots_slam spawn_robot.launch.py world_name:=my_world_0 slam_config:=slam_toolbox_params.yaml run_name:=run1_noise0_std use_rviz:=false
```

`world_name` - имя мира без `.wbt`, `slam_config` - файл настроек в `config/`, `run_name` - имя папки в `bags/`, `use_rviz:=true` включает RViz. Остальные эксперименты отличаются только этими аргументами:

```zsh
world_name:=my_world_0_02 slam_config:=slam_toolbox_params.yaml run_name:=run2_noise002_std
world_name:=my_world_0_1 slam_config:=slam_toolbox_params.yaml run_name:=run3_noise01_std
world_name:=my_world_0 slam_config:=slam_toolbox_tuned.yaml run_name:=run4_noise0_tuned
```

Один круг занимает около `125.7` с, 4 круга - примерно `503` с (останавливал на `515-600` с). Запускать по одному, две симуляции сразу нельзя.

## Ноутбук

Открывать `analysis/analysis.ipynb` внутри контейнера.

## Результаты экспериментов

| запуск | ATE_RMSE одометрия, м | ATE_RMSE SLAM, м | Coverage | IoU |
|---|---|---|---|---|
| `run1_noise0_std` | 0.8619 | 5.8495 | 0.7304 | 0.0206 |
| `run2_noise002_std` | 0.7649 | 5.8945 | 0.6967 | 0.0374 |
| `run3_noise01_std` | 0.7587 | 5.8931 | 0.8084 | 0.0390 |
| `run4_noise0_tuned` | 0.7347 | 8.0455 | 0.6734 | 0.0184 |

## Анализ результатов

- Одометрия во всех запусках едет ровно: `ATE_RMSE` `0.73-0.86` м, ошибка замыкания растет линейно (`0.31 -> 0.63 -> 0.95 -> 1.26` м за 4 круга)
- SLAM на каждом запуске теряется: уже на 1-м круге скачки до 5-9 м, `ATE_RMSE` `5.85-5.89` м на стандарте и `8.05` м на подобранных параметрах
- `Coverage` `0.67-0.81`, но `IoU` низкий (`0.018-0.039`) - из-за скачков `map -> odom` стены и цифры на итоговой карте повернуты и размазаны
- На 1-м круге с новыми штрафами замыкание вышло лучше стандарта (`4.00` м против `6.32` м), но на 2-4 кругах жесткие пороги (`0.65 / 0.70`) и узкое окно угла (`0.1`) не давали петле сработать и скомпенсировать накопленный поворот
- Основная причина - короткий лидар (`3.5` м) на арене `12 x 12` м (часть стен пропадает из сканов) и дропы сканов по очереди TF в контейнере. Ну эта дальность задана самим лидаром робота, так что поменять не можем  
- Прочие параметры запуска также перебирались, но ни к чему хорошему не привело.


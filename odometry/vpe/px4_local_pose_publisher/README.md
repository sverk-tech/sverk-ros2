# px4_local_pose_publisher

Пакет отправляет в PX4 EKF2 **external local position** через
`px4_ros2::LocalPositionMeasurementInterface` (топик
`fmu/in/vehicle_visual_odometry`, сообщение `px4_msgs/VehicleOdometry`) по
uXRCE-DDS. В нём два независимых узла-потребителя под **два источника** внешней
позы — выбирается тот, что соответствует сценарию борта:

| Узел (executable) | Источник | Вход | Сценарий |
|---|---|---|---|
| `pose_subscriber_tf2` (`VpePublisher`) | ArUco-полигон | `/aruco/world_pose` | обрик / гигаобрик с камерой + маркеры |

Оба узла — тонкие: конвертация фреймов ENU/FLU→NED/FRD, честное время выборки
(`timestamp_sample`), предохранитель `allow_send_vio` и watchdog устаревания.
Никакой TF/offset-логики в них нет — она вынесена наружу (ArucoTfNode для ArUco;
`T_mount`/`T_post` из launch для лидара).

---

## Сценарий 1 — ArUco VPE (`pose_subscriber_tf2` / `VpePublisher`)

Берёт готовую позу `base_link` в мировом фрейме (ENU, тело FLU) от внешнего
ArucoTfNode, конвертирует её в NED/FRD и отправляет в PX4 EKF2.

Узел **не** содержит TF/offset-логики — она вынесена в ArucoTfNode. Здесь только
конвертация фреймов, корректное время выборки и отправка в EKF2.

## Зависимости

- ROS 2 Humble
- PX4 v1.15.4 + uXRCE-DDS
- `px4_msgs`, `px4_ros_com` — ветка **release/1.15** (совпадает с прошивкой)
- `px4_ros2_cpp` (форк под 1.15, с `reset_counter` в `VehicleOdometry`)
- `geometry_msgs`, `std_msgs`, `Eigen`

## Запуск

```bash
ros2 launch px4_local_pose_publisher pose_subscriber_tf2.launch.py
# по умолчанию allow_send_vio:=false — в PX4 ничего не уходит.
# после проверки позы/фреймов на земле:
ros2 launch px4_local_pose_publisher pose_subscriber_tf2.launch.py allow_send_vio:=true
```

## Топики

| Направление | Топик | Тип | Описание |
|---|---|---|---|
| Вход | `/aruco/world_pose` | `geometry_msgs/PoseWithCovarianceStamped` | Поза `base_link` в world-фрейме (ENU, FLU), `header.stamp` = время захвата кадра. QoS best_effort. |
| Вход | `/aruco/reset_counter` | `std_msgs/UInt8` | Счётчик discontinuity внешнего estimator (бамп при commit нового offset). QoS reliable + transient_local, KeepLast(1). |
| Выход | `fmu/in/vehicle_visual_odometry` | `px4_msgs/VehicleOdometry` | External local position для EKF2 (через px4_ros2). |

## Параметры

| Параметр | Тип | По умолч. | Описание |
|---|---|---|---|
| `world_pose_topic` | string | `/aruco/world_pose` | Входная поза. |
| `reset_counter_topic` | string | `/aruco/reset_counter` | Входной счётчик сброса. |
| `allow_send_vio` | bool | `false` | Предохранитель: пока false — в PX4 ничего не уходит. |
| `watchdog_rate_hz` | double | `10.0` | Частота watchdog-проверки устаревания (НЕ частота отправки — она on-new). |
| `data_timeout_sec` | double | `0.5` | Таймаут без свежей позы → предупреждение, отправка прекращается. |

`allow_send_vio`, `watchdog_rate_hz`, `data_timeout_sec` можно менять на лету
(`on_set_parameters_callback`), напр. включить отправку без перезапуска:
```bash
ros2 param set /pose_subscriber_tf2 allow_send_vio true
```
Топики (`*_topic`) — только через launch/рестарт (подписки создаются в конструкторе).

`transient_local` QoS передаёт последнее значение `reset_counter` поздно
запущенному VPE. Смена счётчика сообщает PX4 о смене системы координат внешней
оценки.

## Поведение

1. На каждое сообщение `/aruco/world_pose` (`worldPoseCallback`):
   позиция конвертируется ENU→NED (`enu_to_ned_local_frame`), ориентация —
   ENU/FLU→NED/FRD (`ros_to_px4_orientation`, делает **оба** поворота: мировой и
   телесный), `timestamp_sample` берётся из `header.stamp` (время захвата кадра),
   диагональ ковариации переносится со свопом осей, прикладывается актуальный
   `reset_counter` — и измерение **сразу** уходит в EKF2 (on-new, один раз).
2. `watchdogCallback` только следит за устареванием данных и пишет предупреждение;
   он **ничего не отправляет**. При дропауте EKF2 коастит на IMU и сам перестаёт
   фьюзить EV по таймауту — повторная отправка старой/нейтральной позы
   дестабилизировала бы фильтр, поэтому её нет.
3. При смене `reset_counter` EKF2 обрабатывает разрыв как релокализацию.
   Потеря и возврат маркеров сохраняют counter вместе с `map→aruco_map` offset.
4. Covariance floors применяются upstream в ArucoTfNode. VPE переставляет X/Y
   variances при ENU→NED conversion и передаёт их в PX4 без повторной оценки.

## Настройка PX4 и отладка (v1.15.4)

Полный справочник по параметрам EKF2 (что выставить до полёта, что тюнить в
полёте, битовые маски), методам проверки валидности данных и командам
MAVLink-консоли — в отдельном документе:

**→ [`PX4_EKF2_TUNING_AND_DEBUG.md`](PX4_EKF2_TUNING_AND_DEBUG.md)**

Кратко: EV-ядро (`EKF2_EV_CTRL=11`, `EV_NOISE_MD=0`, `GPS/MAG/BARO` off,
`UXRCE_DDS_SYNCT=1`) уже корректно. Перед полётом — `EKF2_EV_DELAY=0` (не 50:
`timestamp_sample` = время захвата + timesync), высоту на лидар (`EKF2_HGT_REF=2`),
indoor-лимиты скорости/наклона. **`EKF2_EV_POS_X/Y/Z` оставить 0** — экстринсик
камеры применяется на стороне ArUco/tf, дублировать его здесь нельзя.

Перед `allow_send_vio:=true` проверь `/aruco/world_pose`, фреймы и
`estimator_aid_src_ev_pos` / `estimator_aid_src_ev_yaw` в логе (см. §6–7 дока).


# Научно-технический аудит программного комплекса AUV Welt

Дата среза: 2026-11-24  
Режим аудита: чтение исходного кода и конфигураций без изменения алгоритмов  
Цель: определить темы публикаций, которые можно обосновать существующим кодом, и отделить реализованные функции от планов и прототипов.

## 0. Область и методика аудита

Проверены рабочие деревья следующих репозиториев:

- `welt_auv`, ветка `try/simulator`, commit `206949a`;
- `welt_rov`, ветка `feature/per-axis-feedback-mode`, commit `04f541b`, включая `src/stingray_core`;
- `simulator`, ветка `try/simulator`, commit `588569a`;
- `sauvc_simulation_assets`, ветка `main`, commit `2f7ef25`;
- `blender_data_sampling`, ветка `master`, commit `9b93c15`.

Часть деревьев содержит незакоммиченные изменения. Поэтому выводы относятся к фактическому состоянию файлов на дату аудита, а не только к указанным commit. Сторонние vendored-библиотеки (`ultralytics`, JSON, старые UUV/Gazebo Classic деревья) не считались собственной реализацией проекта.

Обозначение уверенности:

- **высокая** — подтверждено исполняемым кодом и его включением в launch/build;
- **средняя** — подтверждено кодом или конфигурацией, но не найдено аппаратного лога/испытания либо поведение зависит от внешней библиотеки;
- **низкая** — утверждение следует только из комментария, документа или незафиксированной внешней среды.

«Не найдено» означает, что компонент не обнаружен поиском по `welt_auv/src`, `welt_auv/docker`, `welt_rov/src`, `simulator`, `sauvc_simulation_assets` и `blender_data_sampling` без каталогов сборки и vendored-библиотек. Документы с планами не принимались за реализацию.

## 1. Краткая архитектура существующей системы

### 1.1. Реальный аппарат

Система состоит из двух программных контуров.

1. `stingray_core` запускает драйверы VectorNav, DVL A50, датчика давления, описание аппарата, локализацию и контур управления. Это подтверждается `welt_rov/src/welt_bringup/launch/run_rov.launch.py:10-33, 64-95`: launch включает `vectornav`, `dvl_a50`, `pressure_sensor`, `stingray_core_description`, `stingray_core_localization` и `stingray_core_control`. **Уверенность: высокая.**
2. `welt_auv` запускает mission FSM/планирование, ZED wrapper и YOLO отдельными host-network Docker-контейнерами. `welt_auv/docker/README.md:3-10` фиксирует роли `control`, `zed`, `yolo`; `docker/docker-compose.yml:1-191` задаёт сервисы и общий ROS domain. `stingray_core` в эти образы не входит и обменивается с ними через ROS 2 (`docker/README.md:48-50`). **Уверенность: высокая.**

Контур управления работает с частотой 70 Гц (`welt_rov/src/welt_config/control/stingray_core_control_node.yaml:1-4`) и принимает `/control/data`; в automatic mode линейные поля являются относительными смещениями, а угловые — абсолютными уставками (`:4-10`). Миссия ворот публикует именно такие команды (`welt_auv/src/sauvc/src/sauvc_missions/sauvc_missions/action.py:262-312`). **Уверенность: высокая.**

Распределение по конкретным компьютерам формально не закреплено deployment-файлом. Контейнеры ZED/YOLO требуют ARM64 и NVIDIA runtime (`welt_auv/docker/docker-compose.yml:97-128,160-191`), поэтому предназначены для Jetson. Raspberry CM4 упомянут только в комментариях старого бинарного протокола (`welt_auv/src/welt_communication/include/welt_communication/messages/welt.h:36-37`); активный bringup `welt_rov` использует последовательные линии `/dev/ttyAMA0` и `/dev/ttyAMA3` (`welt_rov/src/welt_config/communication/*.yaml`). Точная карта размещения нод **не найдена**. **Уверенность: высокая для отсутствия формальной карты, средняя для предполагаемого размещения.**

### 1.2. Навигация

Актуальный launch запускает внешний `robot_localization/ekf_node`, а не собственный класс `Localization`: `welt_rov/src/stingray_core/src/stingray_core_localization/launch/localization.launch.py:82-94`. Адаптеры приводят VectorNav, DVL и давление к сообщениям `sensor_msgs/Imu`, `nav_msgs/Odometry` и `PoseWithCovarianceStamped` (`:33-80`). **Уверенность: высокая.**

В исходниках также лежит простой интегратор/комплементарное смешивание IMU и DVL (`.../src/localization.cpp:169-217`), но `CMakeLists.txt:28-114` собирает только четыре адаптера и не собирает `localization.cpp`. Поэтому этот класс не является рабочим фильтром текущего bringup. **Уверенность: высокая.**

### 1.3. Компьютерное зрение и миссии

ZED Mini запускается официальным `zed_ros2_wrapper` с `camera_model:=zedm` (`welt_auv/docker/docker-compose.yml:160-191`). YOLOv8 загружает PyTorch `.pt` через `ultralytics.YOLO` (`.../stingray_object_detection/yolov8_detector.py:30-51`) и выполняет CUDA inference при наличии GPU (`.../yolo_detector_base.py:103-113`, `yolov8_detector.py:71-89`). **Уверенность: высокая.**

3D-подобные координаты bbox вычисляются не по stereo depth, а по известному размеру объекта и pinhole-модели: `Z = real_size*f/size_px`, затем `X,Y` из intrinsics (`.../distance.py:10-41`). Эти значения используются миссией поиска, центрирования и прохода ворот (`gate_sauvc_2027.yaml:1-54`). **Уверенность: высокая.**

### 1.4. Симуляция и генерация данных

`simulator` использует Gazebo Sim: модель содержит гидродинамику, движители, IMU, RGB-камеру и давление (`simulator/descriptions/robots/ball.xacro:165-376`). Ground truth публикуется `PosePublisher` (`:302-318`). `state_adapter.py` превращает его в odometry и псевдо-DVL, обнуляя начало координат при старте (`simulator/stingray_sim/scripts/state_adapter.py:19-98`). **Уверенность: высокая.**

`sauvc_simulation_assets` генерирует воспроизводимые расстановки объектов по зонам с seed и сохраняет manifest (`scripts/generate_random_world.py:18-24,43-63,103-120,144-187`). Ночные прогоны сохраняют мир, сценарий, логи и машинно-читаемый результат (`run-night-tests.sh:72-170`). **Уверенность: высокая.**

Отдельный `blender_data_sampling` генерирует изображения и YOLO bbox с детерминированным sampling/split (`README.md:85-93,113-140,142-200`; `blender_data_sampling/config.py:111-126`). Рабочий профиль SAUVC пока является шаблоном без реальной `.blend`-сцены (`README.md:202-210`). **Уверенность: высокая.**

## 2. Детальный аудит навигации

### 2.1. Является ли фильтр настоящим EKF

Да, в актуальном bringup используется `robot_localization/ekf_node` (`localization.launch.py:82-94`). Это настоящий EKF внешнего ROS 2-пакета. Но собственная реализация математического EKF в репозитории отсутствует; точная версия `robot_localization` не зафиксирована lock-файлом. **Уверенность: высокая/средняя.**

Состояние стандартного `robot_localization` содержит 15 компонент:

`[x,y,z, roll,pitch,yaw, vx,vy,vz, vroll,vpitch,vyaw, ax,ay,az]`.

Это подтверждается 15 булевыми элементами каждого `*_config` в `ekf.yaml:24-30,46-52,64-70`; порядок является контрактом внешнего пакета, а не объявлен собственным типом проекта. **Уверенность: средняя.**

Фактически включены:

- IMU: roll, pitch, yaw и три угловые скорости (`ekf.yaml:22-38`);
- DVL: `vx,vy,vz` (`:44-56`);
- давление: только `z` (`:62-74`);
- линейные ускорения IMU намеренно не включены (`:36-38`);
- камера/VIO не включены. **Уверенность: высокая.**

Модель предсказания и Jacobian находятся во внешнем `robot_localization`, не в репозитории. В конфиге проекта не задаются `process_noise_covariance` и `initial_estimate_covariance`, следовательно используются defaults установленной версии. Явных `Q` и начальной `P` в проекте **не найдено**; искалось в `stingray_core_localization/config`, launch и всех YAML `welt_rov`. **Уверенность: высокая.**

Матрица `R` формируется из входных covariance:

- DVL копирует 6×6 или встраивает 3×3 covariance драйвера; fallback variance `0.01` (`dvl_adapter.cpp:140-175`);
- давление использует фиксированную variance `0.01` из launch (`localization.launch.py:68-79`) и записывает её в `covariance[14]` (`pressure_adapter.cpp:69-82`);
- IMU adapter сохраняет covariance исходного сообщения, поскольку копирует весь `sensor_msgs/Imu` и меняет только frame/quaternion (`imu_adapter.cpp:31-58`).

**Уверенность: высокая.**

Инновации, covariance инноваций `S`, Kalman gain, NIS и NEES в собственных топиках/логах **не найдены**. `print_diagnostics: true` (`ekf.yaml:9-11`) не заменяет запись innovation vectors. Искалось по `innovation`, `NIS`, `NEES`, `mahalanobis`, `reject` в `welt_rov/src`, `welt_auv/src` и simulator. **Уверенность: высокая.**

### 2.2. Невалидный DVL

Адаптер отбрасывает сообщение, если `velocity_valid == false` (`dvl_adapter.cpp:105-111`). В старом неиспользуемом estimator также есть проверка `velocity_valid` и timeout (`localization.cpp:119-129,152-162,192-209`). В актуальном EKF отдельный timeout задаётся глобальным `sensor_timeout: 0.2` (`ekf.yaml:4-5`). **Уверенность: высокая.**

Не найдено:

- проверки bottom-lock/числа лучей/altitude/quality;
- плавного роста `R` при деградации;
- отдельного события dropout;
- статистического gating, настроенного проектом;
- записи raw beam/status в фактическом recorder launch.

Искалось в `dvl-a50/src`, `dvl_adapter.cpp`, localization config и launch. **Уверенность: высокая.**

### 2.3. Системы координат и TF

Реальное описание использует REP-103: `X forward, Y left, Z up` (`neowelt2.urdf.xacro:7-13`). Давление положительно вниз и преобразуется в `odom.z=-depth` (`pressure_adapter.cpp:52-63`). **Уверенность: высокая.**

В интерфейсе управления используется иная прикладная семантика: lateral `+Y` вправо и depth `+Z` вниз; симуляционный adapter явно меняет знаки при переходе к Gazebo/REP-103 (`simulator/stingray_sim/scripts/control_adapter.py:76-94,113-128`). Это не полный NED frame в TF, а смешанный API-контракт. **Уверенность: высокая.**

Статические TF реального аппарата:

- `base_link -> imu_link = (0.30785,-0.00018,0.00447)` м (`neowelt2.urdf.xacro:26-41`);
- `base_link -> dvl_link = (0.048,0,-0.12484)` м (`:58-72`);
- `base_link -> pressure_link = (0.232,0,0.102)` м (`:79-93`).

TF реальной камеры в этом URDF **не найден**. Искалось по `camera`, `zed`, `optical_frame` в `stingray_core_description`, `welt_auv` launch и xacro. **Уверенность: высокая.**

Комментарий утверждает, что firmware DVL уже выдаёт скорость в соглашении `base_link`, поэтому поворот в URDF равен нулю (`neowelt2.urdf.xacro:44-71`). Аппаратный конфиг/лог, подтверждающий эту настройку firmware, не найден. **Уверенность: низкая.**

## 3. Детальный аудит симулятора

### 3.1. Ground truth и датчики

Ground truth pose существует и в Stingray-режиме всегда включается на `/sim/ground_truth/pose` (`upload_rexrov_default.launch.py:109-125,170-177`). Он выражен в world coordinates (`ball.xacro:302-317`). **Уверенность: высокая.**

Модели:

- IMU: штатный Gazebo IMU на `base_link`, 50 Гц (`ball.xacro:336-345`);
- camera: RGB 640×480, 30 Гц, HFOV 60°, offset `(0.4,0,0)` (`:347-375`);
- pressure: `P=P_atm+rho*g*depth`, 10 Гц, `rho=1028`, default noise 0 (`:320-333`; `WaterPressureModel.cpp:15-23`);
- DVL: самостоятельной модели лучей нет. `state_adapter.py:63-89` численно дифференцирует ground-truth pose и публикует тот же `Odometry` как DVL. **Уверенность: высокая.**

Шум/bias/задержки:

- давление поддерживает Gaussian noise и имеет внутренний seed constructor (`WaterPressureModel.cpp:3-13`), но plugin не читает seed и создаёт model без четвёртого аргумента (`WaterPressurePlugin.cpp:52-67`), то есть всегда seed 0;
- в активном xacro `noise_stddev=0.0` (`ball.xacro:325-331`);
- IMU bias/noise, camera noise, transport delay, timestamp jitter и packet dropout явно не заданы;
- DVL noise/bias/delay отсутствуют вместе с beam model.

**Уверенность: высокая.**

Инъекция отказов сенсоров **не найдена**. Воспроизводимость расстановки объектов есть в `sauvc_simulation_assets`, но seed physics/Gazebo и встроенных IMU/camera noise не управляется общей конфигурацией. **Уверенность: высокая.**

### 3.2. Доступные достоверные метрики

Без изменения архитектуры можно вычислить:

- pose/heading/depth error относительно `/sim/ground_truth/pose`;
- mission success rate и elapsed time по seed;
- final gate-relative position и path length;
- частоты ROS topics и end-to-end mission time.

Нельзя достоверно заявлять качество DVL fusion или fault tolerance: псевдо-DVL и odometry происходят из одного ground truth (`state_adapter.py:75-89`) и статистически не независимы. **Уверенность: высокая.**

## 4. Детальный аудит lever arm

Координаты IMU, DVL и pressure заданы в URDF (см. §2.3); camera offset задан только для симулятора (`ball.xacro:352-354`). **Уверенность: высокая.**

Явного вычисления `v_base = v_DVL - ω×r` либо эквивалентной формулы в DVL driver/adapter **не найдено**. `dvl_adapter.cpp:115-124` копирует компоненты velocity без поправки. Одновременно сообщение имеет `header.frame_id=dvl_link`, но `child_frame_id=base_link` (`:115-124`), а комментарий утверждает firmware alignment. Поэтому нельзя доказать ни корректную lever-arm compensation, ни её отсутствие внутри DVL firmware. **Уверенность: высокая для кода, низкая для firmware.**

Смещение IMU не используется для компенсации центростремительного и тангенциального ускорения. Смещение camera не включено в real URDF/TF. Проверка двойной коррекции невозможна без конфигурации DVL firmware; в коде второй явной коррекции нет. **Уверенность: высокая/средняя.**

Истинная angular velocity частично доступна в Gazebo IMU; `state_adapter.py` вычисляет только `angular.z` из конечной разности yaw (`:63-87`). Полного вектора истинной angular velocity и angular acceleration отдельным ground-truth topic нет. **Уверенность: высокая.**

## 5. Детальный аудит компьютерного зрения

- RTAB-Map package, launch, config или dependency **не найден**. Искалось по `rtabmap`, `RTAB-Map`, `rtab-map` во всех пяти репозиториях. Единственное содержательное упоминание находится в плане будущего сравнения (`welt_rov/SAUVC_2027_DEVELOPMENT_PLAN.md:662-701`), а не в коде. **Уверенность: высокая.**
- Visual odometry ZED не настроена проектом явно. Wrapper клонируется с изменяемой ветки `master` (`docker/zed/Dockerfile:36-46`) и запускается только с `camera_model:=zedm` (`docker-compose.yml:189-191`). Поэтому defaults конкретной внешней версии, публикацию pose/depth и их параметры из репозитория установить нельзя. **Уверенность: высокая.**
- Semantic landmark integration/map update по YOLO **не найдено**; YOLO публикует только `BboxArray` (`yolo_detector_base.py:136-180,212-239`). **Уверенность: высокая.**
- Production-модель — `.pt`; файл намеренно исключён из Git и монтируется runtime (`docker/README.md:38-40`; `docker-compose.yml:117-124`). ONNX и TensorRT engine pipeline **не найдены**. **Уверенность: высокая.**
- USB и simulator camera имеют 640×480@30 (`docker-compose.yml:151-158`; `ball.xacro:347-363`). Фактические ZED resolution/FPS не закреплены и не подтверждены логом. **Уверенность: высокая.**
- ZED depth topic не подключён к detector и не включён в Compose contract. Возможная публикация wrapper зависит от его defaults. **Уверенность: высокая.**
- `pos_x,pos_y,pos_z` объекта получаются по monocular known-size estimate, а не из depth/point cloud (`distance.py:21-39`). Это даёт 3D-координаты в camera projection sense, но не метрически надёжную stereo 3D localization. Frame и timestamp в `BboxArray` не заполняются в `yolov8_detector.py:94-170`. **Уверенность: высокая.**
- Detector оставляет только одну, наиболее уверенную детекцию каждого класса (`yolov8_detector.py:104-140`), что ограничивает multi-object tracking/semantic mapping. **Уверенность: высокая.**

## 6. Детальный аудит вычислительной архитектуры

### 6.1. Размещение и интерфейсы

Jetson-контур, подтверждённый Compose:

- ZED wrapper — service `zed`;
- YOLO — service `yolo`, NVIDIA runtime/GPU;
- mission/planning — service `control`, ARM64 requirement прямо не задан, но описан как onboard container.

Доказательство: `welt_auv/docker/docker-compose.yml:1-18,97-128,160-191`. **Уверенность: высокая.**

Raspberry Pi/CM4: активный deployment manifest **не найден**. Старый `WeltMessage` содержит комментарий `raspberry_cm4 to STM`, но checksum check при parse закомментирован (`welt.cpp:59-65`) и `pack` помечен TODO (`:30`). Это прототип/legacy, а не доказательство текущей архитектуры. **Уверенность: высокая.**

STM32: `stingray_core_communication` использует serial/Hydrolib; thruster и pressure links настроены на `/dev/ttyAMA0` и `/dev/ttyAMA3`, 115200 baud (`welt_rov/src/welt_config/communication/thruster.params.yaml:1-11`, `pressure.params.yaml:1-10`). Конкретная STM32 firmware и её версия в проверенных репозиториях **не найдены**. **Уверенность: высокая.**

### 6.2. Docker, DDS и сеть

Onboard контейнеры используют host network, `ROS_DOMAIN_ID=1`, default `rmw_fastrtps_cpp` (`docker-compose.yml:8-15,106-117,169-180`). Simulator использует CycloneDDS только на loopback (`:40-55,64-80`). **Уверенность: высокая.**

Тяжёлые topics:

- raw/rectified image от ZED к YOLO (`docker-compose.yml:122-127`);
- debug image от YOLO при `debug=True` (`yolo_detector_base.py:174-180,236-239`);
- возможные ZED depth/point cloud не закреплены Compose и могут публиковаться wrapper defaults.

Так как `network_mode: host`, эти DDS topics могут попасть на физическую сеть при общей discovery; traffic shaping, compression и DDS partition **не найдены**. **Уверенность: средняя.**

Контур управления настроен на 70 Гц, simulator control adapter — 50 Гц (`control_adapter.py:55`). Измеритель реального jitter/deadline misses **не найден**. Синхронизация часов NTP/chrony/PTP и проверка timestamp offset **не найдены**. Искалось по соответствующим ключам в Docker, launch, scripts и configs. **Уверенность: высокая.**

## 7. Детальный аудит Jetson

Из репозитория можно установить только программные основы контейнеров:

- ZED base: `stereolabs/zed:5.5-devel-l4t-r36.5` (`docker/zed/Dockerfile:1-5`);
- README связывает его с JetPack 6.2.2, а YOLO base — с L4T r36.3.0 (`docker/README.md:41-47`);
- YOLO получает `gpus: all` и выполняет CUDA PyTorch (`docker-compose.yml:97-128`).

**Уверенность: высокая для tags, средняя для фактической host runtime.**

Точная модель Orin, RAM, JetPack host, CUDA, cuDNN, TensorRT, доступные `nvpmodel`, clocks и storage **не найдены**. Также **не найдены**:

- интеграция `jtop`/`tegrastats`;
- thermal throttling flags;
- fan profile/control;
- лог мощности, температуры, частот CPU/GPU и потребления камеры;
- синхронизированный benchmark latency/W.

Искалось по `nvpmodel`, `tegrastats`, `jtop`, `thermal`, `thrott`, `fan`, `power` в Docker, scripts и launch; найденные power nodes относятся к электронике аппарата, а не Jetson telemetry. **Уверенность: высокая.**

## 8. Таблица 12 потенциальных тем

Проценты — инженерная оценка готовности именно к воспроизводимой публикации, а не доля написанного кода.

| № | Тема | Готовность | Необходимые доработки | Доступный эксперимент сейчас | Трудоёмкость | Риск достоверности |
|---:|---|---:|---|---|---:|---|
| 1 | Отказоустойчивое комплексирование IMU/DVL/pressure/camera | 25% | Подключить camera/VIO; зафиксировать Q/P/R; innovation logging; fault injection; независимый GT | IMU+DVL+depth EKF replay/sim ablation без камеры | 20–35 чел.-дн. | высокий |
| 2 | Semantic SLAM YOLO + RTAB-Map | 5% | Весь RTAB-Map/VIO pipeline, TF/timestamps, semantic landmarks, evaluation bags | Только независимый YOLO benchmark | 35–60 чел.-дн. | очень высокий |
| 3 | Подводная калибровка ZED Mini через иллюминатор | 10% | Housing geometry, underwater calibration datasets, stereo/depth evaluation, refractive model | Сбор checkerboard данных и сравнение factory/underwater calibration | 15–30 чел.-дн. | высокий |
| 4 | ROS 2 simulator измерителей и отказов | 45% | Реалистичный DVL beams/bottom-lock; IMU bias; delays/dropouts; unified seed; bags/metrics | GT pose/depth/mission Monte Carlo по seed | 20–35 чел.-дн. | средний |
| 5 | Распределённая Jetson+Pi+STM32 архитектура | 35% | Зафиксировать deployment, telemetry, clocks, DDS QoS, latency/jitter/network tests | ROS graph/topic bandwidth и serial latency inventory | 12–22 чел.-дн. | средне-высокий |
| 6 | Гидроакустика против vision | 25% | Стабилизировать pinger stack, GT bearing/range, синхронные сценарии и datasets | Dry replay отдельных bearing и bbox streams | 20–35 чел.-дн. | высокий |
| 7 | Adaptive EKF | 8% | Innovation access, adaptation law, gating/stability proof, baselines, fault datasets | Только baseline fixed-covariance EKF | 30–50 чел.-дн. | очень высокий |
| 8 | Visual Servoing по YOLO | 65% | Timestamp/frame semantics, depth validation, tracking, safety/stale tests, pool repetitions | Gate search/centering/pass в sim и бассейне | 8–15 чел.-дн. | средний |
| 9 | Синтетические подводные датасеты | 70% | Рабочая SAUVC `.blend`; domain randomization protocol; real test set; ablation/sim-to-real | Teknofest generation; YOLO bbox validation; deterministic split | 10–20 чел.-дн. | средний |
| 10 | Lever-arm IMU/DVL/camera | 20% | Firmware audit; full extrinsics; ω×r and acceleration terms; high-rate GT; ablations | Offline magnitude/sensitivity study по URDF offsets | 15–28 чел.-дн. | высокий |
| 11 | Постепенные отказы датчиков | 10% | Drift/ramp/stuck models; residuals; detector; labelled fault runs; detection metrics | Только ручной DVL invalid/dropout test | 25–45 чел.-дн. | очень высокий |
| 12 | Энергия и thermal Jetson Orin | 10% | Hardware inventory; tegrastats/jtop logger; nvpmodel matrix; synchronized workload/latency | Нельзя достоверно провести только из репозитория | 8–15 чел.-дн. + стенд | высокий |

## 9. Карточки тем: фактическое состояние и экспериментальная пригодность

### 9.1. Отказоустойчивое комплексирование IMU, DVL, давления и камеры — 25%

**Полностью реализовано:** ROS 2 EKF fusion IMU orientation/angular rates, DVL velocity и pressure Z; invalid DVL отбрасывается. Доказательства: `ekf.yaml:22-74`, `dvl_adapter.cpp:105-177`, `pressure_adapter.cpp:52-84`. **Уверенность: высокая.**

**Частично:** covariance входов есть, но Q/P не закреплены; timeout есть, но статистического FDI и camera fusion нет. **Уверенность: высокая.**

**Нет:** camera/VIO measurement, innovations/NIS/NEES, adaptive covariance, controlled faults, независимый pool ground truth.

**Данные:** runtime topics существуют; автоматический полный rosbag recorder не найден. Video recorder пишет только MP4 (`welt_auv/src/welt_launch/launch/recorder.launch.py:53-67`).

**Метрики сейчас:** sim pose RMSE формально вычислим, но DVL зависим от GT; real — availability, topic rate, drift on closed loop только при внешней разметке. Достоверные NIS/NEES пока невозможны.

**Изменения:** instrumentation и experiment layer не требуют смены архитектуры; camera measurement и fault manager потребуют расширения localization.

**Риски:** неизвестные defaults Q/P; frame ambiguity DVL; отсутствие time sync; simulator leakage ground truth → DVL.

### 9.2. Semantic SLAM с YOLO и RTAB-Map — 5%

**Полностью:** YOLO bbox inference.

**Частично:** ZED wrapper потенциально публикует stereo/depth, но это не закреплено конфигом; bbox имеет приблизительные 3D координаты.

**Нет:** RTAB-Map, visual odometry integration, map, semantic landmarks, data association, loop closure evaluation.

**Эксперимент без смены архитектуры:** можно записать ZED+YOLO bags и запускать SLAM offline как новый исследовательский контур; публикационный результат без его реализации невозможен.

**GT/данные/метрики:** GT отсутствует; можно считать detection mAP на размеченном наборе, но не ATE/RPE/semantic map precision.

**Риски:** underwater texture/turbidity, refraction, dynamic illumination, approximate monocular range, unpinned ZED wrapper.

### 9.3. ZED Mini через плоский иллюминатор — 10%

**Полностью:** запуск модели `zedm`.

**Частично:** используются `CameraInfo` и rectified RGB topics (`docker-compose.yml:122-127`), но источник calibration — внешний wrapper/камера.

**Нет:** параметры иллюминатора, refractive indices, расстояние camera-window, underwater stereo calibration, calibration images/results, depth error study.

**Эксперимент:** возможен без изменения основной архитектуры — записывать raw/rectified/depth/CameraInfo для известной мишени на разных расстояниях и углах.

**GT/метрики:** нужен внешний метрический стенд. Метрики: reprojection error, depth bias/RMSE, scale error vs distance/angle, valid-depth fraction.

**Риски:** нельзя отделить calibration от refraction без геометрии housing; ZED internal rectification может скрыть применённые параметры.

### 9.4. ROS 2-симулятор навигационных измерителей и отказов — 45%

**Полностью:** dynamics/thrusters, GT pose, RGB camera, IMU, pressure, ROS bridge, seeded scene layout.

**Частично:** pressure noise model; pseudo-DVL; repeatable mission batches.

**Нет:** DVL beams, bottom-lock, bias/delay/dropout/failure injection, unified seed, sensor truth metadata.

**Эксперимент:** Monte Carlo mission success/trajectory error по расстановкам уже возможен (`run-night-tests.sh:184-198`). Навигационный fault paper — после новых sensor models.

**GT/данные:** GT pose и exact object placements есть; logs/result JSON сохраняются, rosbag sensor streams — нет.

**Метрики:** success rate, time, path/depth/heading error; после fault layer — detection delay, false alarm, degradation curves.

**Риски:** текущая модель — сфера 500 кг, не геометрия реального AUV (`ball.xacro:50-86`); controller использует GT-derived odometry.

### 9.5. Jetson Orin + Raspberry Pi + STM32 — 35%

**Полностью:** контейнерное разделение ZED/YOLO/mission; ROS 2 DDS; serial/Hydrolib links.

**Частично:** legacy UDP/CM4 message и hardware bridge; фактическое размещение core неизвестно.

**Нет:** versioned deployment manifest, node-to-host mapping, CPU/network/power telemetry, clock sync, measured jitter.

**Эксперимент:** инвентаризация ROS graph по hostname, `ros2 topic bw/hz/delay`, control callback jitter, serial RTT, DDS loss under image load — без смены архитектуры.

**GT/данные:** ground truth для latency можно получить аппаратными/clock timestamps после синхронизации; текущих записей нет.

**Метрики:** CPU/GPU/RAM, bandwidth, latency percentiles, deadline misses, packet loss, startup recovery.

**Риски:** clocks; host-network DDS discovery; незакреплённые версии; тяжёлый image traffic.

### 9.6. Гидроакустика и vision — 25%

**Полностью:** UART pinger driver/bridge и hydroacoustic centering action существуют в `sauvc`; vision gate stack существует. `sauvc_pinger_finder` и `HydroacousticCenteringTwistActionServer.cpp:29-140` принимают bearing и формируют yaw command. **Уверенность: высокая.**

**Частично:** launch pinger в missions закомментирован (`sauvc_launch/launch/missions.launch.py:115`); два метода не имеют общего experiment contract.

**Нет:** единый target/GT, синхронный dataset, сравнимые operating ranges, acoustic simulator.

**Эксперимент:** bench replay возможен; честное сравнение требует бассейна и единой цели либо специально сформулированного сравнения способов наведения.

**Метрики:** bearing MAE, detection probability, time-to-acquire, range/visibility robustness, energy/compute. Сейчас достоверно не вычисляются из сохранённых данных.

**Риски:** сравниваются разные физические задачи и дальности; отсутствие GT; multipath и optical turbidity.

### 9.7. Adaptive EKF — 8%

**Полностью:** fixed-covariance baseline на `robot_localization`.

**Частично:** DVL covariance может приходить от драйвера, invalid samples удаляются.

**Нет:** adaptation law, innovation access, covariance matching, bounds, proof/stability analysis, NIS tests.

**Эксперимент:** baseline replay возможен, adaptive comparison — нет.

**Метрики:** ATE/RPE, velocity/depth RMSE, ANIS, ANEES, consistency coverage; последние требуют GT и logged P/innovations.

**Риски:** нельзя называть изменение входного `R` по эвристике adaptive EKF без статистической валидации; unobservable states and correlated sensors.

### 9.8. Visual Servoing по YOLO — 65%

**Полностью:** enable detector → yaw search → bbox-based centering/approach → pass gate FSM (`gate_sauvc_2027.yaml:1-54`). Search выполняет дискретные yaw steps; visual control проверяет confidence, stale timeout, finite range и ограничивает offsets (`action.py:190-317`).

**Частично:** range estimate, target freshness и sim tests; нет tracking/filtering и точных message timestamps.

**Нет:** stereo depth integration, formal visual-servo Jacobian/IBVS/PBVS, stability proof, repeatable pool statistics.

**Эксперимент сейчас:** seeded simulation и pool gate mission без изменения архитектуры.

**GT/данные:** simulator has pose/object GT; night runner stores logs, not bbox time series. Real pool GT absent; video can provide manual labels.

**Метрики:** success rate, acquisition/centering/pass time, final lateral error, lost-target count, command smoothness, detection latency/FPS. Для pool final error нужен внешний camera/markers.

**Риски:** known-size range bias from partial/rotated bbox; one detection/class; command semantics are stepwise rather than continuous servo; no bbox header timestamp.

### 9.9. Синтетические подводные датасеты — 70%

**Полностью:** Blender sampling, object/camera/light/color/mist randomization, bbox projection validation, YOLO export, deterministic seed/split, manifest and unit tests. Key code: `blender_runtime.py:_sample_valid_frame`, `run_blender_sampling`; `config.py:SamplingConfig`; `export.py`. **Уверенность: высокая.**

**Частично:** old Teknofest scene/results exist; SAUVC profile is placeholder. Gazebo assets provide competition geometry and seeded layout but are not wired to automatic dataset annotation.

**Нет:** real SAUVC Blender scene, depth/segmentation export, real held-out benchmark, domain-gap metrics, training experiment records.

**Эксперимент:** train baseline on real-only vs synthetic-only vs mixed; evaluate on one frozen real pool set. Main architecture need not change.

**GT/данные:** exact synthetic bbox labels and manifest exist; `results/teknofest` contains rendered images and `teknofest_bboxes.json`. Real labelled GT not found.

**Метрики:** mAP50-95, precision/recall per class, calibration, robustness strata, synthetic/real feature-distance; runtime FPS on Jetson as separate outcome.

**Риски:** sim-to-real gap; bbox projection does not model visibility/occlusion perfectly; template SAUVC assets; leakage across random splits of near-identical scenes.

### 9.10. Lever-arm effect — 20%

**Полностью:** physical offsets for IMU/DVL/pressure in URDF.

**Частично:** TF graph allows generic transforms; angular rate exists from IMU.

**Нет:** explicit `ω×r`, angular-acceleration correction, camera extrinsic, firmware compensation evidence, dedicated tests.

**Эксперимент:** offline sensitivity using logged angular rates and known offsets; stronger pool experiment requires trajectories with yaw/roll excitation and independent GT.

**Метрики:** velocity residual vs `ω×r`, RMSE before/after compensation, innovation whiteness, trajectory drift.

**Риски:** unknown DVL internal compensation; frame metadata ambiguity; correction may be applied twice if firmware already translates velocity to CG.

### 9.11. Постепенные отказы — 10%

**Полностью:** stale/invalid DVL handling only.

**Частично:** mission bbox stale timeout (`action.py:242-245`) and control command/sensor timeouts exist, but they detect loss, not gradual degradation.

**Нет:** ramp bias, scale-factor drift, increasing noise, stuck-at/intermittent models; residual-based detector; labelled fault logs.

**Эксперимент:** manual topic manipulation can test hard dropout, but no reproducible gradual-fault campaign exists.

**Metrics:** detection delay, false positive rate, missed fault rate, minimum detectable slope, navigation degradation; currently unavailable.

**Risks:** adaptive filter can mask fault; shared GT source in simulator; no innovation stream.

### 9.12. Jetson energy and thermal — 10%

**Полностью:** GPU-enabled workloads and container boundaries.

**Частично:** image tags suggest JetPack generation; no telemetry.

**Нет:** exact hardware, power modes, clocks, fan policy, synchronized power/thermal logger and throttling detection.

**Эксперимент:** after adding a measurement-only harness, compare ZED-only, YOLO PT FP16 and full mission under each `nvpmodel`; this does not alter autonomy architecture.

**Metrics:** average/peak W, J/frame, FPS/W, p50/p95 latency, temperature rise, clock/throttle duty, dropped frames.

**Risks:** software power estimates need validation; ambient/water cooling changes results; container tags do not prove host versions.

## 10. Три лучшие темы для публикации прямо сейчас

### 1. Visual Servoing по YOLO для поиска и прохода ворот

Это наиболее близкий к end-to-end результат: detector, range estimate, search FSM, bounded control, simulator GT и night-run harness уже связаны. Минимальная сильная работа — не заявлять новый общий метод visual servoing, а исследовать **устойчивость дискретного perception-to-control алгоритма поиска и прохода ворот при вариациях положения, освещения и ошибок оценки дальности**.

Нужны 8–15 чел.-дн.: bbox/command logging, fixed seeds, 100+ simulation runs, 20–30 pool runs, manual/external GT and failure taxonomy.

### 2. Генерация синтетических подводных датасетов с воспроизводимой domain randomization

Инфраструктура генерации и metadata наиболее зрелая и автономная. Публикационный вклад должен быть подтверждён real held-out set и ablation: real-only, synthetic-only, mixed; отдельные ablations mist/light/color/camera pose.

Нужны 10–20 чел.-дн., если SAUVC `.blend` и реальная разметка доступны. Без real test set получится только engineering report.

### 3. Воспроизводимый ROS 2/Gazebo стенд для regression testing миссий AUV

Уже есть GT, native Stingray topics, seeded competition assets, replay and machine-readable outcomes. Сейчас это скорее mission-level simulator, а не simulator навигационных отказов. Корректная близкая публикация: **reproducible scenario-based validation of autonomous underwater missions**, с открытым описанием fidelity limits.

Нужны 10–18 чел.-дн. для rosbag/trajectory metrics, fixed simulator seeds, automatic success oracle and validation against a small pool set. Полная тема датчиков/отказов потребует 20–35 чел.-дн.

## 11. Лучшая тема после бассейновых испытаний

**Visual Servoing по YOLO с активным поиском ворот и переходом sim-to-real.**

Она лучше всего использует уже существующую вертикаль: одинаковые ROS topics и миссия в simulator/real, seeded randomized scenarios, GPU YOLO and physical control. Для научной состоятельности бассейновая серия должна содержать:

- минимум 20–30 независимых стартов с варьируемыми azimuth/range/lateral offset;
- фиксированные model/config commits;
- video + bbox + odometry + commands + mission events in one clock domain;
- external/manual GT gate pose or at least calibrated overhead camera;
- success criterion defined before experiment;
- confidence intervals, not only mean success;
- разбор failure modes: no detection, false target, range bias, stale detection, control overshoot.

После таких испытаний можно честно сравнить synthetic-only, sim-tuned и pool-tuned variants либо search-on/off and known-size/stereo-depth ranging.

## 12. Информация, которую невозможно получить из репозитория

1. Точная модель Jetson Orin, RAM, carrier board, storage and power supply.
2. Фактические JetPack/L4T/CUDA/cuDNN/TensorRT versions on host and inside private YOLO base.
3. `nvpmodel`, clocks, fan profile, temperatures, throttling and power telemetry.
4. Точная Raspberry Pi/CM4 model and actual node placement.
5. STM32 model, firmware source/version, loop rates, watchdog and communication timing.
6. DVL firmware version/config, mounting rotation compensation, beam geometry/status and whether lever arm is already compensated.
7. VectorNav model/firmware, output frame convention, calibration and covariance quality.
8. Pressure sensor calibration, density correction and temperature compensation.
9. Real ZED resolution/FPS/exposure, serial, USB topology, depth mode, wrapper commit and actually published topic list.
10. Camera housing geometry, flat-port material/thickness/distance and refractive indices.
11. Camera-to-base extrinsics on the real vehicle.
12. Hardware time synchronization and measured clock offsets.
13. Pool/ocean rosbag datasets with all raw sensors, TF, commands and diagnostics.
14. Independent ground truth for real trajectories and object poses.
15. Trained `.pt` model, its dataset composition, training config, class metrics and calibration.
16. Real power/thermal/network/control-jitter measurements.
17. Environmental conditions: turbidity, illumination, water temperature/salinity, pool geometry.

## 13. Рекомендуемая последовательность дальнейших действий

1. **Заморозить экспериментальный baseline.** Записать commit/submodule SHA, Docker image digest, YOLO hash and ROS graph for one known-good run.
2. **Сделать measurement-only flight recorder.** Rosbag: raw IMU, DVL raw/status and adapted velocity, pressure, EKF odometry/covariance/diagnostics, images/CameraInfo, bbox, `/control/*`, thrusters, TF, mission events and `/clock`; metadata: host clocks and configs.
3. **Проверить frames/extrinsics before algorithms.** Measure camera TF; verify DVL firmware rotation and velocity reference point; document ENU/REP-103 versus control API signs.
4. **Инструментировать baseline EKF.** Pin Q/P defaults explicitly; expose innovations/S where possible; compute NIS and, in simulator, NEES. Do not call it adaptive yet.
5. **Устранить simulator circularity at experiment level.** Keep `/sim/ground_truth/pose` only for scoring; implement independent IMU/DVL/pressure measurement models with independent seeded noise before navigation claims.
6. **Run publication candidate A now:** 100–500 seeded visual-servo simulation runs, save complete trajectories/bboxes/commands and failure taxonomy.
7. **Prepare pool protocol before pool day.** Fixed randomized start table, external GT, safety abort, success criterion, minimum N and environmental log.
8. **Run publication candidate B in parallel:** complete SAUVC Blender profile and freeze a real pool test set before training synthetic/mixed variants.
9. **Only after clean bags:** choose between lever-arm, adaptive EKF and gradual-fault paper using observed residuals. These topics are premature without recorded innovations and GT.
10. **For architecture/Jetson paper:** first inventory hardware and add synchronized `tegrastats`/network/control-jitter logging; otherwise claims remain descriptive.

## 14. Итог

Проект уже имеет три реально полезных research assets: end-to-end gate mission with YOLO, reproducible scenario runner with simulator ground truth, and a deterministic Blender-to-YOLO dataset pipeline. Самые слабые места для навигационных публикаций — отсутствие полных experiment logs, independent ground truth, explicit EKF noise matrices/innovations, realistic DVL simulation and verified sensor extrinsics/frames. Поэтому прямо сейчас наиболее защищаемы публикации по visual servoing, synthetic data and reproducible mission testing; adaptive EKF, semantic SLAM, gradual faults and lever-arm compensation пока являются направлениями разработки, а не уже реализованными результатами.

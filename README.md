# Manipolatore mobile per la rimozione di muri

Progetto tecnico del corso **Robotics Lab 2026** (Prof. Mario Selvaggio, Università di Napoli Federico II).
Autore: Paolo Iaccarino.

Un manipolatore mobile, formato da una base Clearpath Husky A200 e da un braccio Universal Robots UR5e, deve raggiungere una destinazione lungo un percorso in cui alcune porte sono chiuse da muri rimovibili: blocchi rossi di 0,40 × 0,10 × 0,35 m e 1 kg. Il robot riconosce il passaggio bloccato, si allinea davanti al muro con il lidar, lo afferra con un detachable joint guidato dalla telecamera sul polso, lo posa di lato e riprende la navigazione.
Il tutto utilizza: ROS 2 Humble, Gazebo Fortress, ros2_control, Nav2, slam_toolbox, AMCL, robot_localization, twist_mux, aruco_ros e PCL.

La missione, eseguita da `mission_coordinator.py`:

1. porta il braccio nella posa di trasporto, con la telecamera rivolta in avanti;
2. se la mappa non è conosciuta fa un giro sul posto, perché il lidar vede solo il semipiano anteriore;
3. invia la destinazione a Nav2 e considera bloccato il passaggio in due casi: con la mappa salvata, quando Nav2 avvia una manovra di recupero e la costmap mostra un ostacolo che nella mappa non c'è; senza mappa, quando un segmento della scansione lungo quanto il muro coincide con un muro rosso visto dalla telecamera;
4. se il muro è a più di 2 m, porta la base in un punto lungo la normale del muro e la gira verso di esso;
5. allinea la base a 0,75 m dalla faccia del muro;
6. sceglie dalla mappa il lato del deposito (sinistra o destra); se nessun lato è libero la missione si ferma;
7. esegue la presa: `approach`, `grasp`, `attach`, `lift`, controllo con il lidar che il muro si sia sollevato, poi `place`, `lower`, `release`. Infine, il braccio torna nella posa di trasporto;
8. svuota le costmap e invia di nuovo la destinazione; ripete i passi 3-8 per ogni muro trovato sul percorso, finché non raggiunge la destinazione.

## Requisiti

- Computer Linux con Docker; il repository deve trovarsi dentro la propria cartella home.
- Facoltativa: scheda NVIDIA con [`nvidia-container-toolkit`](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html) per la grafica accelerata. Senza, in `docker_scripts/docker_run_container.sh` togliere dalla riga `docker run` l'opzione `--gpus all` e le tre opzioni `--env` di NVIDIA: Gazebo userà la grafica software.

Il container (immagine `rl_project_img`, container `rl_project_cont`) fornisce Ubuntu 22.04, ROS 2 Humble e Gazebo Fortress.

## Avvio rapido

```bash
cd ~
git clone https://github.com/iaccapaolo/Progetto-ROBOTICS-LAB.git
cd Progetto-ROBOTICS-LAB
chmod +x start.sh connect.sh docker_scripts/*.sh
./start.sh
```

`start.sh` costruisce l'immagine la prima volta, avvia il container con `src/` montata come `/home/user/ros2_ws/src`, compila con `colcon build --symlink-install` e apre un terminale già configurato. Se il container è già in esecuzione apre un altro terminale, come `./connect.sh`. Il container viene eliminato all'uscita; `build/` e `install/` si ricompilano a ogni avvio.

Nel terminale del container:

```bash
ros2 launch husky_ur_navigation mission.launch.py
```

Il coordinatore stampa ogni passo e alla fine `Mission completed in ... s, walls removed: 1`. Per ricompilare dopo una modifica, senza riavviare il container:

```bash
cd ~/ros2_ws && colcon build --symlink-install && source install/setup.bash
```

## Uso

Questi sono i comandi più usati, da lanciare nel terminale del container. L'elenco completo di comandi e argomenti dei launch è nell'appendice A della relazione ([`DOC/main.pdf`](DOC/main.pdf)).

| Mondo | Contenuto |
| --- | --- |
| `arena` (predefinito) | due stanze, porta chiusa da `wall_1` con marker ArUco; mappa salvata in `maps/arena.*` |
| `wall`, `wall_plain` | il robot e un muro davanti, con e senza marker: per il solo braccio |
| `office` | tre stanze mai mappate, due muri senza marker; destinazione in (7, 0) |
| `office_test` | `office` con un blocco grigio fisso della forma del muro, da ignorare |
| `warehouse` | capannone di tre stanze con arredi da Gazebo Fuel e tre muri senza marker; destinazione in (10,3, 0) |

```bash
# missione: arena, SLAM, muro riconosciuto dalla profondità
ros2 launch husky_ur_navigation mission.launch.py
# arena con la mappa salvata e il marker ArUco
ros2 launch husky_ur_navigation mission.launch.py use_slam:=false wall_detection:=aruco
# ambienti mai mappati
ros2 launch husky_ur_navigation mission.launch.py world:=office goal_x:=7.0 goal_y:=0.0
ros2 launch husky_ur_navigation mission.launch.py world:=warehouse goal_x:=10.3 goal_y:=0.0
# tutti i nodi senza coordinatore, per eseguire i passi a mano
ros2 launch husky_ur_navigation mission.launch.py mission:=false
# solo simulazione e braccio, poi un moto alla posa di osservazione e un passo di presa
ros2 launch husky_ur_control simulation.launch.py world:=wall
ros2 action send_goal --feedback /arm/move_arm husky_ur_interfaces/action/MoveArm "{pose: {position: {x: 0.62, y: 0.0, z: 0.40}, orientation: {x: 0.0, y: 1.0, z: 0.0, w: 0.0}}}"
ros2 action send_goal --feedback /arm/grasp_step husky_ur_interfaces/action/GraspStep "{command: approach}"
# nuova mappa dell'arena (salvata in src/navigation/maps, poi ricompilare il pacchetto)
ros2 launch husky_ur_navigation map_arena.launch.py
# guida da tastiera, con priorità su Nav2 e allineamento
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/platform/cmd_vel_teleop
```

Argomenti di `mission.launch.py`:

- `world`, il mondo di Gazebo (descritto nella tabella sopra):
  - `arena` (default)
  - `office`
  - `office_test`
  - `warehouse`
- `use_slam`, come il robot si localizza:
  - `true` (default): SLAM, senza mappa. Il passaggio bloccato si riconosce da lidar e telecamera insieme.
  - `false`: mappa salvata e AMCL. La mappa salvata esiste solo per `arena`.
- `wall_detection`, da dove viene la posa del muro per la presa:
  - `depth` (default): immagine di profondità, funziona anche con i muri senza marker (`office`, `office_test`, `warehouse`).
  - `aruco`: marker ArUco sul muro (`arena`, `wall`). Solo in questo caso parte `aruco_single`.
- `goal_x`, `goal_y`, la destinazione nel frame `map` (m), dove il robot arriva rivolto verso l'asse x della mappa:
  - `6.0`, `0.0` (default)
  - qualunque altro valore float.
- `mission`, se avviare il coordinatore della missione:
  - `true` (default)
  - `false`: tutti i nodi senza coordinatore, per eseguire i passi a mano.
- `rviz`, se aprire RViz:
  - `true` (default)
  - `false`
- `nav_delay`, i secondi di attesa tra l'avvio della simulazione e quello della navigazione:
  - `15.0` (default)
  - qualunque altro valore in secondi.
- `remove_walls`, solo con `use_slam:=true`, per provare la navigazione senza muri, usato per mappare un ambiente sconosciuto:
  - `false` (default)
  - `true`: toglie i muri rimovibili dalla simulazione.

La sequenza di presa completa è `approach`, `grasp`, `attach`, `lift`, `place` (con `side: left` o `right`), `lower`, `release`. Gazebo parte in pausa e `start_simulation.py` lo avvia quando i controller sono attivi.

## Architettura in breve

Base e braccio sono due sottosistemi con topic separati (`/platform/...`, `/arm/...`) ma un solo modello in Gazebo e un solo `controller_manager`.

| Nodo | Pacchetto | Ruolo |
| --- | --- | --- |
| `start_simulation.py` | `husky_ur_description` | carica e attiva i controller, sgancia i muri, toglie la pausa a Gazebo |
| `magnet_gripper.py` | `husky_ur_description` | fa da pinza per gli altri nodi: aggancia il muro più vicino al punto di presa |
| `ekf_node` | `robot_localization` | odometria da ruote e giroscopio, `odom → base_link` |
| `twist_mux` | `twist_mux` | sceglie il comando della base: tastiera (100), allineamento (50), Nav2 (10) |
| `arm_control_node` (`ArmControlNode`) | `husky_ur_control` | rette cartesiane, CLIK, dinamica inversa; server di `MoveArm` |
| `wall_grasp_node` | `husky_ur_control` | sequenza di presa con controlli TF; server di `GraspStep`, client di `MoveArm` |
| `wall_detector_node` | `husky_ur_control` | posa del muro senza marker e muri rossi da lontano (PCL) |
| `aruco_single` | `aruco_ros` | posa del marker 201 in `arm_base_link` (solo con `wall_detection:=aruco`) |
| `laser_align_node` | `husky_ur_navigation` | segmenti della scansione lunghi quanto il muro; server di `AlignBase` |
| `mission_coordinator.py` | `husky_ur_navigation` | missione; eredita da `blocked_passage.py` (riconoscimento del blocco, `BasicNavigator`) |
| `map_arena.py` | `husky_ur_navigation` | percorso fisso per costruire la mappa salvata |
| Nav2, AMCL, `map_server`, `slam_toolbox` | esterni | navigazione, localizzazione, mappa |

| Nome | Tipo | Publisher / server | Subscriber / client |
| --- | --- | --- | --- |
| `/arm/move_arm` | action `MoveArm` | `arm_control_node` | `wall_grasp_node`, coordinatore |
| `/arm/grasp_step` | action `GraspStep` | `wall_grasp_node` | coordinatore |
| `/platform/align_base` | action `AlignBase` | `laser_align_node` | coordinatore |
| `/navigate_to_pose` | action `NavigateToPose` | Nav2 | coordinatore |
| `/platform/joint_states` | `sensor_msgs/JointState` | `joint_state_broadcaster` | `arm_control_node`, `robot_state_publisher` |
| `/arm_effort_controller/commands` | `std_msgs/Float64MultiArray` | `arm_control_node` | `arm_effort_controller` |
| `/arm/gripper/attach`, `/arm/gripper/detach`, `/arm/gripper/state` | `std_msgs/Empty`, `String` | `wall_grasp_node` / `magnet_gripper.py` | `magnet_gripper.py` / `arm_control_node`, `wall_grasp_node` |
| `/aruco_single/pose`, `/wall_detector/pose` | `geometry_msgs/PoseStamped` | `aruco_single`, `wall_detector_node` | `wall_grasp_node` |
| `/wall_detector/far`, `/wall_segments` | `geometry_msgs/PoseArray` | `wall_detector_node`, `laser_align_node` | coordinatore |
| `/platform/cmd_vel_unstamped` | `geometry_msgs/Twist` | `twist_mux` | controller delle ruote |

L'elenco completo dei topic è nell'appendice A della relazione. Le action sono definite in `interfaces/action/`.

## Struttura del repository

```text
Progetto-ROBOTICS-LAB/
├── start.sh, connect.sh      # avvio del container e terminali aggiuntivi
├── docker_scripts/           # Dockerfile e script del corso
├── DOC/                      # relazione, guida al codice (workflow/), architettura (architettura/)
└── src/
    ├── description/          # pacchetto husky_ur_description: modello del robot, controller, mondi, avvio di Gazebo
    │   ├── urdf/             # robot completo, ros2_control del braccio, sensori, pinza
    │   ├── config/           # controllers.yaml, localization.yaml (EKF), twist_mux.yaml
    │   ├── models/           # wall, wall_plain e arredi da Gazebo Fuel
    │   ├── worlds/           # arena, wall, wall_plain, office, office_test, warehouse
    │   ├── scripts/          # start_simulation.py, magnet_gripper.py
    │   └── launch/           # gazebo.launch.py
    ├── control/              # pacchetto husky_ur_control: braccio e visione
    │   ├── include/, src/    # classi KDL, arm_control_node, wall_grasp_node, wall_detector_node
    │   ├── config/           # arm_params.yaml
    │   └── launch/           # simulation.launch.py: simulazione, braccio, visione
    ├── interfaces/           # pacchetto husky_ur_interfaces: action MoveArm, GraspStep, AlignBase
    └── navigation/           # pacchetto husky_ur_navigation: mappa, navigazione, missione
        ├── config/           # navigation.yaml, slam.yaml, mission.yaml
        ├── launch/           # navigation, slam, mission, map_arena
        ├── maps/             # arena.pgm, arena.yaml
        ├── rviz/             # viste di RViz
        ├── scripts/          # blocked_passage.py, mission_coordinator.py, map_arena.py
        └── src/              # laser_align_node.cpp
```

## Risultati in breve

Valori misurati in simulazione.

- Braccio, base ferma (fisica a 1 ms): errore di posizione a fine moto sotto 0,11 mm; trasporto del muro al deposito con fisica a 3 ms: 0,85-1,37 mm.
- Posa del marker: errori di 0,6, 0,2 e 1,5 mm e 0,2° rispetto a Gazebo; la posa dalla profondità coincide con quella ArUco entro 0,12 mm nel piano, 1,2 mm in quota e 0,12°.
- Colore: muro accettato con il 91-100% di punti rossi da 1 a 4,2 m; blocco grigio in `office_test` scartato (0%).
- Prove ripetute con il codice attuale (fisica a 3 ms): 19 missioni riuscite su 20.
  - `warehouse`, tre muri, SLAM: 5 su 5 in 135,6 s in media.
  - `office`, due muri: 3 su 3 in 122,9 s.
  - Arena con lo SLAM: 6 su 6 in circa 57 s.
  - Arena con la mappa salvata (AMCL): 5 su 6 in circa 48 s.
- Localizzazione: lo SLAM sbaglia in media di 5-9 cm, contro 0,3-1,2 m della sola odometria. AMCL sbaglia di 13 cm, più dell'odometria, e l'unico fallimento viene da lì.
- Posa del muro rispetto a Gazebo: 1,7-1,9 mm con ArUco, 1,4-2,5 mm con la profondità, sugli stessi muri. Errore laterale dopo l'allineamento: 0,5-2,9 cm in media.
- Errore finale del braccio sotto 1,3 mm in tutti i moti delle prove, anche con il muro agganciato.

### Limiti noti

- **AMCL dopo una rotazione sul posto** (problema aperto): con la mappa salvata attuale, dopo uno `Spin` di Nav2 la stima di AMCL si scosta dalla posa reale. In una prova su sei il bordo della porta è stato preso per un secondo muro. La missione con lo SLAM non ne è toccata.
- Con la mappa salvata è previsto un solo ostacolo nuovo alla volta.
- Ogni muro isolato rosso della forma giusta viene trattato come un blocco, anche se non chiude un passaggio.
- L'ingombro di Nav2 è 2D: il braccio nella posa di trasporto sporge di 15 cm, a più di 0,7 m da terra, e non è protetto dalle costmap.
- La pinza non ha un sensore di contatto: l'aggancio è un giunto di Gazebo, abilitato dai controlli TF.
- 

## Crediti

- **Corso RoboticsLab2026:** script Docker (`ros2_docker_scripts`), struttura del file di avvio del robot (`iiwa.launch.py` di `ros2_sensors_and_actuators`), classi KDL e `ros2_kdl_node` con il suo file di avvio (`ros2_kdl_package`), file di SLAM e navigazione, viste RViz e `reach_goal.py` (`ros2_fra2mo`), struttura dei nodi (`ros2_package`) e del pacchetto delle interfacce (`ros2_package_interfaces`), immagine del marker (`arucotag` di `ros2_iiwa`).
- **Librerie:** modello dell'Husky, parametri del controller delle ruote e dell'EKF (Clearpath: `clearpath_platform_description`, `clearpath_control`, `clearpath_sensors_description`); `ur_description`; `aruco_ros` e `twist_mux` (PAL Robotics); `slam_toolbox`, Nav2 e `nav2_simple_commander`; `robot_localization`; PCL, OpenCV, `cv_bridge`, `image_geometry`; `tf2`, `tf2_kdl`, `tf2_eigen`; mondo vuoto ed esempio del giunto staccabile di Gazebo.
- **Modelli di Gazebo Fuel** (OpenRobotics, https://app.gazebosim.org/OpenRobotics), in `description/models/`. CC-BY 4.0: `forklift`, `pallet` (Pallet_Standard), `pallet_jack`, `pallet_rack`, `picking_shelves` (Cole Biesemeyer); `storage_rack`, `metal_cabinet`, `white_cabinet`, `office_chair` (OfficeChairGrey; Wan Yi Seow); `desk`, `trash_bin` (Roselle Carmen); `large_crate`. CC0: `cardboard_box`. Modifiche: modelli statici, collisioni a scatole, texture ridotte a 1024 pixel, rosso e arancione resi gialli in `pallet_rack` e `forklift`; ogni `model.config` riporta autore, licenza e modifiche.
- **Documentazione di ROS 2:** tutorial sulla creazione delle action e su server e client delle action (C++ e Python).
- **Articolo:** M. Basiri, J. Gonçalves, J. Rosa, A. Vale, P. Lima, *An autonomous mobile manipulator to build outdoor structures consisting of heterogeneous brick patterns*, SN Applied Sciences 3:558, 2021, https://doi.org/10.1007/s42452-021-04506-7.
- **Idee senza codice:** segmentazione a distanza di salto di `laser_segmentation` (A. J. Tudela); divisione negli spigoli del metodo split-and-merge; da Basiri et al. allineamento con il lidar entro 2 m, riconoscimento del muro dalla lunghezza dei segmenti, costmap dal solo lidar, coordinamento della missione; presa magnetica dalla competizione MBZIRC 2020.

## Origine del codice

**Corso:** un repository di RoboticsLab2026. **Libreria:** un pacchetto ROS o Gazebo esterno. **Nuovo:** scritto per questo progetto, con l'aiuto dell'assistente di IA.

| File | Origine |
| --- | --- |
| `docker_scripts/` | Corso (`ros2_docker_scripts`), con le dipendenze del progetto |
| `start.sh`, `connect.sh` | Nuovo |
| `description/urdf/`, `scripts/` | Nuovo, con le macro `a200` (Clearpath) e `ur_robot` |
| `description/config/` (tranne `twist_mux.yaml`), `worlds/`, arredi in `models/` | Libreria (Clearpath, Gazebo, Gazebo Fuel), adattati |
| `description/config/twist_mux.yaml` | Nuovo |
| `description/launch/gazebo.launch.py` | Corso (`iiwa.launch.py`), esteso |
| `control/include/`, `src/kdl_*.cpp`, `src/arm_control_node.cpp`, `launch/`, `config/` | Corso (`ros2_kdl_package`), ridotto e adattato all'UR5e |
| `control/src/wall_grasp_node.cpp`, `wall_detector_node.cpp` | Nuovo |
| `interfaces/` | Corso (`ros2_package_interfaces`), action nuove |
| `navigation/config/`, `launch/`, `rviz/`, `scripts/blocked_passage.py` | Corso (`ros2_fra2mo`), estesi; `mission.launch.py` con la struttura del launch di navigazione del corso (`fra2mo_navigation.launch.py`); `mission.yaml` ed `map_arena.launch.py` nuovi |
| `navigation/scripts/mission_coordinator.py`, `map_arena.py`, `src/laser_align_node.cpp` | Nuovo |
| `navigation/maps/` | Generato con `slam_toolbox` e `map_saver_cli` |

## Uso di strumenti di intelligenza artificiale

Il progetto è stato sviluppato con l'aiuto di Claude (Anthropic): ricerca di pacchetti e repository di riferimento, lettura degli articoli, discussione dell'architettura, proposta di codice e configurazioni, scrittura dei nodi indicati come **Nuovo**, analisi di mappe, misure e log delle prove, ricerca delle cause dei fallimenti e documentazione.

- **Fasi 0-6.2:** l'autore ha inserito ogni modifica nel repository, eseguito le prove in simulazione e revisionato il codice.
- **Fase 6.3** (ambiente mai mappato, muro senza marker): l'assistente ha scritto le modifiche in un ramo separato e le ha verificate con prove sintetiche, simulazioni senza interfaccia grafica e la simulazione cinematica del braccio; l'autore ha eseguito le missioni complete e deciso l'unione.
- **Fase 6.4** (più muri): l'autore ha scelto l'impostazione (muri indicizzati, missione ripetuta, memoria dei muri, posa di trasporto centrale, colore insieme alla forma, criterio del lato di deposito, capannone con arredi da Fuel, muro visto di spigolo, fisica a 3 ms) ed eseguito gran parte delle missioni; l'assistente ha scritto codice e mondo, cercato e adattato i modelli di Fuel con licenza aperta, analizzato log e registrazioni e provato le modifiche su mappe e scansioni sintetiche e con una base cinematica simulata.
- **`twist_mux`, verifica della presa, ingombro con il braccio:** l'autore ha scelto le estensioni; l'assistente ha scritto configurazione e codice e li ha provati in simulazioni senza interfaccia grafica.
- **Revisione finale:** la revisione del codice, il refactoring (libreria KDL ridotta, robustezza di `arm_control_node`, funzioni sulla mappa con NumPy, esplorazione automatica per la mappa salvata, `navigation.yaml` ridotto) e la riscrittura di README e documentazione sono stati fatti con Claude Code.

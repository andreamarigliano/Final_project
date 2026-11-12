# Robotic Sample Library

Progetto finale di Robotics Lab con ROS 2 Humble e Ignition Gazebo.

## Idea del progetto

Un robot mobile trasporta un vassoio con un campione fino al banco di
manipolazione. Il braccio preleva il campione e lo deposita nello
scomparto previsto. Il mobile lascia il banco dopo la conferma del deposito.

## Struttura prevista

- `src/sample_library_description` — mondo Gazebo e modelli della cella.
- `src/sample_library_mission` — coordinamento tra mobile e manipolatore.
- `src/sample_library_bringup` — avvio della simulazione.

## Ambiente

Il progetto usa ROS 2 Humble e Ignition Gazebo Fortress. Lo sviluppo e
i test sono stati eseguiti nel container basato sull'immagine `cw1`,
con la cartella `FinalPJ` montata in `~/ros2_ws/src`.

Per l'avvio attuale servono il bridge Gazebo–ROS 2, TF2, Nav2 Map Server,
AMCL e Nav2 Lifecycle Manager. RViz2 serve per la verifica grafica.

## Compilazione e avvio

Nel container, dalla root del repository montato:

```bash
cd ~/ros2_ws/src
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
ros2 launch sample_library_bringup sample_library.launch.py
```

Il launch apre il mondo `sample_library` con il banco e la base
differenziale `library_mobile`. Avvia anche il bridge Gazebo–ROS 2,
la trasformazione statica del LiDAR e la localizzazione sulla mappa.

## Stato attuale

- `sample_library_description` contiene il mondo Gazebo e la base
  differenziale con plugin `DiffDrive` e LiDAR 2D.
- `sample_library_bringup` contiene il launch, la mappa di occupazione
  e la configurazione di avvio della localizzazione.
- La base risponde ai comandi ROS 2 su `/model/library_mobile/cmd_vel`.
  Odometria, scansioni LiDAR e tempo simulato arrivano su ROS 2.
- Il Lifecycle Manager attiva automaticamente Map Server e AMCL.
  In RViz, la scansione si sovrappone alla faccia del banco nella posa
  iniziale. Durante le manovre molto vicine al banco è stato osservato
  uno scostamento, ancora da quantificare.

## Verifica dell'avvio

In un secondo terminale dello stesso container:

```bash
ros2 lifecycle get /map_server
ros2 lifecycle get /amcl
ros2 run tf2_ros tf2_echo map library_mobile/base_link \
  --ros-args -p use_sim_time:=true
```

I due nodi devono risultare `active`. Con la base ferma alla partenza,
la traslazione nel frame `map` deve essere vicina a `[-2.0, 0.0, 0.0]` m.

Per visualizzare il risultato, avvia `rviz2 --ros-args -p use_sim_time:=true`.
Imposta `map` come Fixed Frame, aggiungi il display Map su `/map` con
Reliable e Transient Local e il display LaserScan su
`/model/library_mobile/scan` con Best Effort.

## Prossime tappe

1. Configurare Nav2 e raggiungere autonomamente un primo goal a distanza
   dal banco.
2. Aggiungere camera e ArUco per l'allineamento finale al banco.
3. Integrare Armando, la stima della posa del campione e la sequenza
   cartesiana di prelievo e deposito.
4. Coordinare la missione con azioni ROS 2 e verificare il caso in cui
   il braccio richiede al mobile di correggere il parcheggio.

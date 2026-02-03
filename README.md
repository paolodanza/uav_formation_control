Multi-UAV Fleet Control & Path Planning

Questo repository contiene un framework sviluppato in MATLAB per la simulazione, il controllo e la pianificazione di traiettorie per droni singoli e flotte (UAV Fleet). Il progetto integra tecniche di controllo ottimo (LQR) e algoritmi di ottimizzazione euristica (PSO) per la gestione di formazioni e inseguimento di percorsi.
🚀 Funzionalità Principali

    Controllo Ottimo (LQR): Implementazione di regolatori lineari quadratici per la stabilizzazione del singolo drone e della flotta.

    Path Planning: Generazione di traiettorie complesse e gestione del costo del percorso.

    Ottimizzazione PSO: Utilizzo dell'algoritmo Particle Swarm Optimization per la ricerca di parametri ottimi o traiettorie senza vincoli.

    Formazioni di Flotta: Script dedicati alla gestione di formazioni (es. triangolare) e controllo coordinato.

📂 Struttura del Progetto

    NUOVO_fleet_control.m: Script principale. Avvia la simulazione del controllo della flotta.

    ControlloLQR_drone.m: Implementazione del controllo LQR per un singolo UAV.

    path_planning.m / generate_path.m: Script per la generazione di traiettorie.

    PSO/: Cartella contenente l'algoritmo di ottimizzazione, la funzione obiettivo e gli script iterativi.

    uav_plot/: Funzioni dedicate alla visualizzazione grafica 3D e al plotting delle traiettorie.

🛠 Requisiti

    MATLAB (consigliata versione R2020b o successiva)

    Control System Toolbox

🏁 Come iniziare

    Clona la repository:
    Bash

    git clone https://github.com/tuo-username/nome-repo.git

    Apri MATLAB e spostati nella cartella del progetto.

    Esegui il file main:
    Matlab

    run('NUOVO_fleet_control.m')
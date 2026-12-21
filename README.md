# Simulatore Braccio Robotico Planare 2 DOF + Asse Z (Pennarello) — Arduino Uno & Vercel [v3.0]

Applicazione web completa per la simulazione e il controllo reale di un braccio robotico planare 2 DOF (RR) con **3° asse per l'altezza del pennarello**, pronta per **VS Code** e **Vercel**.

## Funzionalità principali (v3.0)
- **Cinematica Diretta e Inversa** (`/api/calcola` su Vercel + fallback locale automatico) con scelta Gomito basso / Gomito alto.
- **Zona raggiungibile reale dei motori**: visualizza sul grafico SVG sia l'area teorica (`|L₁-L₂| ≤ r ≤ L₁+L₂`) sia la zona effettivamente raggiungibile entro i limiti Min/Max dei motori.
- **Interpolazione cartesiana rettilinea ("Linee dritte")**: suddivide automaticamente i tratti a penna GIÙ in micro-punti cartesiani per disegnare segmenti davvero dritti sul foglio (e confrontare visivamente linee dritte vs curve).
- **Movimento sincronizzato o sequenziale**: spunta per muovere gli assi insieme oppure uno alla volta.
- **Disegno a mano libera + Testo vettoriale + Forme rapide + Excel (`.xlsx`)**: disegna trascinando sul piano SVG, scrivi parole (es. `CIAO`), carica forme rapide o importa/esporta traiettorie Excel con colonna `Penna (SU/GIÙ)`.
- **Grafico didattico degli angoli nel tempo (`θ₁`, `θ₂` e bande Penna GIÙ)** con cursore live durante il Play.
- **Calibrazione Guidata (Wizard goniometro) + Memoria EEPROM su Arduino Uno**: calcola automaticamente Offset e Fattore di Scala da due misure reali e li salva permanentemente in EEPROM.
- **Pulsante STOP di Emergenza** (`ESC` o click): interrompe il movimento anche a metà corsa su Arduino e solleva subito il pennarello.
- **Controllo USB diretto (Web Serial)** + **Export `.ino`** (Firmware USB Live o Stand-alone in `PROGMEM` per Servo 3 pin o Stepper STEP/DIR).

## Avvio locale in VS Code
```bash
npm start
```
Poi apri `http://localhost:3000` in Chrome o Edge (richiesti per Web Serial).

## Deploy su Vercel
Carica la cartella su GitHub e importala su [vercel.com](https://vercel.com) (oppure esegui `npx vercel`): `vercel.json` configura automaticamente `public/` e `/api/calcola`.

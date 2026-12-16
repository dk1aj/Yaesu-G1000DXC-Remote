# Yaesu G-1000DXC Remote

ESP32-Projekt zur Fernsteuerung des Yaesu G-1000DXC über EXT-CONTROL. Die Firmware bietet WLAN/DHCP, UDP-Empfang, Radio-Live-Knob/PST, Hamlib rotctld, Positionssimulation und Diagnose-LEDs. GPIO18/19 starten LOW und werden zentral sicherheitsgesteuert. Der Betreiber bestätigt für die manuell installierte ORDER-#029-Firmware den physischen Betrieb von CW/CCW, STOP, GO, PARK, GO nach PARK sowie ADS1115-Positionsfeedback mit 16-Punkt-Interpolation und automatischer Positionierung. OVERLAP wird ab tatsächlicher Position 330° ausgewählt, wenn der kürzere zulässige Weg dies ergibt. `Rotor Control: ENABLED` ist operatorbestätigt. Kalibriergenauigkeit und elektrische Messwerte sind damit nicht unabhängig nachgewiesen. GPIO25 ist die rote Bewegungs-LED, GPIO26 die gelbe Heartbeat-LED mit Startselbsttest. I²C nutzt GPIO21/22 mit 100 kHz und prüft beim Boot ADS1115 0x48 mit begrenztem Timeout. Brownout-Untersuchung bleibt `DEFERRED`, Brownout-Detektor `ENABLED`.

Es gibt keine Exklusivität für die Bedienoberfläche: Radio Live Knob, Hamlib rotctld sowie bereits verfügbare PowerShell-, Python- und andere Clients dürfen ihre vorhandenen Protokollpfade nutzen. Historische Protokoll- und COM14-Befunde bleiben im Prüfprotokoll erhalten; die aktuelle Funktionsabnahme für ORDER #029 ist die Betreiberbestätigung aus ORDER #030.

- [SPEC.md](SPEC.md) · Anforderungen und Schnittstellen
- [Plan.md](Plan.md) · Phasen, Abnahmen und Rückverfolgung
- [RUNBOOK.md](RUNBOOK.md) · Betrieb, Diagnose und Wiederherstellung
- [STATUS.md](STATUS.md) · aktueller Fortschritt
- [CHANGELOG.md](CHANGELOG.md) · Historie
- [Prüfprotokoll](docs/test-protocol.md) · Betreiberbefunde und Messverfahren
- [Werkzeuge](docs/tooling.md) und [Projektregeln](AGENTS.md)

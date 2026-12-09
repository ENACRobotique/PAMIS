# PAMIs 2026

Carte basée sur un ESP32-S3.

- [Documentation du composant stepper et calcul de la rampe d'accélération](components/stepper/README.md)

- [ESP-IDF installation Guide](https://docs.espressif.com/projects/esp-idf/en/latest/esp32/get-started/linux-setup.html)

# Configuration

Lancer le "SDK Configuration Editor", et configurer le SSID et le mot de passe du réseau WiFi auquel le PAMI doit se connecter.

## Accéder à l’interface web de l’ESP32

1. Renseigner le nom du réseau Wi-Fi (SSID) et son mot de passe dans le
   SDK Configuration Editor, sous `WiFi network credentials`.
2. Relever l’adresse IP du PAMI dans le message `Got IP: …` du moniteur série
3. Saisir `http://<adresse-IP>/`. HTTPS ne fonctionne pas.

Si le PAMI ne parvient pas à rejoindre le réseau configuré, il crée un point
d’accès Wi-Fi de secours. Connecter l’ordinateur ou le téléphone à ce réseau
(`WiFi AP SSID`, `Pami AP` par défaut), avec le mot de passe configuré dans
`WiFi AP Password`. Ouvrir ensuite [http://192.168.4.1/](http://192.168.4.1/).

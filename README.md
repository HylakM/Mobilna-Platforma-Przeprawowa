# Mobilna platforma przeprawowa – prototyp wystawowy

Materiały do pracy inżynierskiej **„Projekt mobilnej platformy przeprawowej”**
(AGH, Wydział Inżynierii Mechanicznej i Robotyki, kierunek Automatyka Przemysłowa i Robotyka).

Repozytorium zawiera kod sterujący, projekt elektroniki, modele CAD oraz instrukcję uruchomienia
czteronożnego robota kroczącego ze składanymi skrzydłami. Robot jest prototypem wystawowym
pojedynczego robota przęsłowego, opartym na koncepcji samoskładającego się mostu opisanej w artykule:

> Szuba A., Mikulik J., Szuba T., *Self-Assembling/Disassembling Military Bridge Made of Collectively
> Intelligent Bridge Span-Robots on Legs to Enhance Assault Capabilities*, Problemy Mechatroniki.
> Uzbrojenie, Lotnictwo, Inżynieria Bezpieczeństwa, 16 (3), 2025, 79–104,
> doi:[10.5604/01.3001.0055.2662](https://doi.org/10.5604/01.3001.0055.2662)

## Najważniejsze parametry

- 4 nogi w układzie O-O-P: dwa serwomechanizmy MG996R i siłownik liniowy Actuonix L12 na każdą nogę
- składane skrzydła napędzane przekładnią zębatą (2 × MG996R)
- mikrokontroler ESP32, dwa sterowniki PWM PCA9685 (adresy 0x40 i 0x43) na magistrali I2C
- zasilanie z akumulatora Li-Po 3S przez trzy przetwornice XL4016
- chód kłusem, obrót w miejscu, sterowanie bezprzewodowe padem przez Bluetooth (Bluepad32)
- konstrukcja drukowana metodą FDM z PLA+

## Zawartość

| Katalog | Zawartość |
|---|---|
| [`SRC/MobilnaPlatforma/`](SRC/MobilnaPlatforma/) | program sterujący (Arduino IDE, ESP32) |
| [`INSTRUKCJA/`](INSTRUKCJA/) | instrukcja uruchomienia i obsługi robota (PDF + źródło LaTeX) |
| [`SCHEMAT/`](SCHEMAT/) | schematy elektryczne w KiCad 10 wraz z bibliotekami symboli oraz eksport do PDF |
| [`CAD/`](CAD/) | modele części i złożeń w programie SolidWorks (Pack and Go, złożenie główne `RobotV4.SLDASM`) |

### Nagrania

Nagrania chodu robota są dołączone jako pliki do pobrania w zakładce
[Releases](../../releases) (nie są przechowywane w repozytorium ze względu na rozmiar):

- `PierwszeKroki.mp4` – pierwsze próby chodu robota,
- `FinalnaWersja.mp4` – działanie ostatecznej wersji robota.

## Szybki start

1. Zainstalować Arduino IDE, pakiet płytek `esp32_bluepad32` oraz bibliotekę *Adafruit PWM Servo Driver Library*.
2. Otworzyć `SRC/MobilnaPlatforma/MobilnaPlatforma.ino`, wybrać płytkę *ESP32 Dev Module* i wgrać program.
3. Podłączyć akumulator, włączyć wyłącznik główny i połączyć pad.
4. Przyciskiem B rozłożyć nogi, spustem RT podnieść korpus, lewą gałką sterować chodem.

Szczegóły, w tym lista komend portu szeregowego (115 200 bit/s), znajdują się w
[instrukcji uruchomienia](INSTRUKCJA/Instrukcja_uruchomienia.pdf).

## Autor

Mateusz Hyla

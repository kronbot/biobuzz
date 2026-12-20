## Record & replay — Biobuzz

### Debug motoare din controller

OpMode-ul `Debug - Motors`, din grupul `KronBot`, afișează un meniu pe Driver
Station. Setările pot fi schimbate la INIT; motoarele rulează numai după PLAY.

| Comandă pe gamepad 1 | Acțiune |
| --- | --- |
| ↑ / ↓ | Selectează rândul: grup, putere sau sensul unui motor. |
| ← / → pe rândul Grup | Alege circular unul dintre cele opt grupuri. |
| ← / → pe rândul Putere | Schimbă puterea cu 5%, între 0% și 100%; inițial 10%. |
| ← / → pe rândul unui motor | Alege REVERSE / FORWARD pentru motorul respectiv. |
| X pe PlayStation / A pe Xbox, ținut apăsat | Rulează grupul; eliberarea oprește motoarele. |
| O pe PlayStation / B pe Xbox | Oprește rularea. |

Grupurile sunt: drivetrain; intake + transfer; transfer; intake; feeder; shooter;
transfer + feeder + shooter; transfer + feeder + shooter + intake. Puterea este
comună motoarelor din grup; sensurile sunt independente și se păstrează la
schimbarea grupului.
La STOP se restabilesc direcțiile de la intrarea în OpMode.

Navigarea și orice modificare opresc rularea. Eliberează X/A, apoi apasă din nou
pentru a porni. Un motor lipsă blochează întregul grup; celelalte grupuri rămân
utilizabile. Testul folosește `RUN_WITHOUT_ENCODER` și `setPower`, independent de
calibrarea shooter-ului, PIDF, cameră și localizare. Telemetria arată puterea
comandată, ticks/s și poziția encoderului.

### Structura record-replay

Implementarea urmează structura din `FTC_TestRobot`:

- `opmodes/teleop/RecorderOp.java`: moștenește clasa de condus, înregistrează direct
  CSV-ul și închide writer-ul la oprire.
- `opmodes/autonomous/ReplayOp.java`: `LinearOpMode` cu încărcare CSV, așteptare
  PLAY, bucla de interpolare/corecție din referință și oprire în `finally`.
- `opmodes/autonomous/ReplayTimeline.java`: ordinea cadrelor și timpul redării,
  înghețat cât timp se așteaptă un AprilTag.
- `utils/RecordingFormat.java`: antetul CSV, numele fișierelor și modurile de condus.

Cele patru clase Blue/Red Recorder/Replay sunt doar puncte de intrare în Driver
Station. Nu există `RecordingSession`, `ReplayController`, `Alliance`,
`InitializationState` sau `InitializationDiagnostics`.

| Alianță | Înregistrare | Redare | Fișier pe Control Hub |
| --- | --- | --- | --- |
| Albastră | Recorder - Blue Alliance | Replay - Blue Alliance | `/sdcard/robot_recording_blue.csv` |
| Roșie | Recorder - Red Alliance | Replay - Red Alliance | `/sdcard/robot_recording_red.csv` |

Directorul este `Constants.RECORDING_DIRECTORY`, implicit `/sdcard`. Numele sunt
`RecordingFormat.BLUE_FILE_NAME` și `RED_FILE_NAME`. Ambele opmode-uri folosesc
`RecordingFormat.file(...)` și afișează calea completă în telemetrie.

### Utilizare

1. Selectează recorderul alianței. La INIT se deschide direct CSV-ul final și se
   scrie antetul, ca în referință. **INIT începe o înregistrare nouă și înlocuiește
   fișierul anterior al aceleiași alianțe**, inclusiv dacă anulezi înainte de PLAY.
2. Recorderul pornește automat din constantele culorii sale, descrise mai jos.
   În INIT poți reaplica acele constante cu D-pad sus, alege stânga/dreapta sau
   încărca ultima poziție din replay cu D-pad jos. Verifică `Start pose source`
   și coordonatele înainte de PLAY.
3. Apasă PLAY și condu. Verifică `Recording: ACTIVE`, calea și numărul de cadre.
   Eșantionarea țintește 20 ms; schimbările de mecanisme, autoaim, Triangle, L3 și R3
   sunt salvate imediat. Bufferul este golit cel puțin o dată la 0,5 s.
4. Apasă STOP. Writer-ul este închis și mesajul devine `SAVED` sau `FAILED`.
   Fișierul există deja; nu se folosește `.tmp` și nu se redenumește nimic.
5. Pune robotul în aceeași poziție fizică și orientare, apoi selectează replay-ul
   aceleiași alianțe. Verifică numărul de cadre și durata, apoi apasă PLAY.

### Poziția de început a recorderului

În `utils/Constants.java`, completează câte o pereche X/Y pentru fiecare culoare și parte:

| Recorder | X (inch) | Y (inch) | Orientare (grade) |
| --- | --- | --- | --- |
| Blue stânga | `BLUE_RECORDER_LEFT_START_X` | `BLUE_RECORDER_LEFT_START_Y` | `BLUE_RECORDER_START_HEADING_DEG` |
| Blue dreapta | `BLUE_RECORDER_RIGHT_START_X` | `BLUE_RECORDER_RIGHT_START_Y` | `BLUE_RECORDER_START_HEADING_DEG` |
| Red stânga | `RED_RECORDER_LEFT_START_X` | `RED_RECORDER_LEFT_START_Y` | `RED_RECORDER_START_HEADING_DEG` |
| Red dreapta | `RED_RECORDER_RIGHT_START_X` | `RED_RECORDER_RIGHT_START_Y` | `RED_RECORDER_START_HEADING_DEG` |

Valorile inițiale pentru ambele culori sunt `(9, 9, 90°)` în stânga și
`(135, 9, 90°)` în dreapta; înlocuiește-le cu pozițiile măsurate pe teren.
Orientarea este comună celor două poziții ale aceleiași culori.
Recorderul pornește din stânga. În INIT, D-pad stânga/dreapta selectează
poziția, iar D-pad sus reaplică poziția implicită din stânga. Reapasă direcția
dorită și după modificări din Panels. L3 în timpul înregistrării resetează
poziția folosind constantele recorderului pentru partea curentă (după X).
Conversia grade → radiani se face în cod. Constantele generale `LEFT_START_X`,
`RIGHT_START_X`, `START_Y` și `START_HEADING_DEG` rămân pentru TeleOp normal.

Primul cadru CSV conține poziția efectiv selectată. Replay-ul își ia originea
din acel cadru; schimbarea constantelor nu modifică înregistrările existente.
Pentru o origine nouă, înregistrează din nou traseul.

### Poziția finală din replay → driving

La terminarea unui replay pornit cu PLAY, inclusiv la STOP înainte de final,
se salvează ultima poziție măsurată de follower: X, Y și heading în radiani.
Se folosește estimarea reală a odometriei, nu destinația din ultimul rând CSV;
această diferență contează dacă replay-ul are erori sau este oprit înainte de final.

Fișierul este `lastPose.txt` în `Constants.RECORDING_DIRECTORY`, implicit
`/sdcard/lastPose.txt`, compatibil cu vechiul format de trei linii. O salvare
completă înlocuiește poziția precedentă. Telemetria afișează `Replay position:
SAVED` și coordonatele sau `SAVE FAILED` cu eroarea. Un INIT anulat/eșuat,
recorderul și driving-ul nu suprascriu această poziție.

După replay, fără să muți robotul:

1. Selectează `Driving - Blue Alliance` sau `Driving - Red Alliance` și apasă INIT.
2. Apasă **D-pad jos — Load saved position**, pe gamepad 1, înainte de PLAY.
3. Verifică `Start pose source: Saved replay position` și coordonatele afișate.
4. Apasă PLAY; driving-ul continuă din poziția încărcată.

Dacă fișierul lipsește, e incomplet sau conține valori invalide, telemetria
afișează eroarea și poziția curent selectată rămâne neschimbată. Nu se mai
folosesc coordonate fictive de rezervă. Poziția salvată este comună celor două
culori și reprezintă ultimul replay rulat.

Dacă încărcarea CSV-ului sau inițializarea eșuează, replay-ul oprește motoarele
și păstrează pe ecran `Replay error` și calea fișierului până apeși STOP. PLAY nu
pornește un replay invalid. Eroarea completă este scrisă și în log cu tag-ul
`Replay`. Astfel, eroarea inițială nu mai este ascunsă de avertismentul SDK
`ended prematurely ... not monitoring for the start condition`.

Recorderul folosește exact comenzile TeleOp-ului corespunzător:
Triangle schimbă referința de condus, L2 peste 50% ține autoaim-ul activ,
R1/L1 țin intake-ul și transferul înainte/invers și feeder-ul invers la 25%.
R2 peste 50% comandă transferul înainte și feeder-ul înainte la 80% numai cât
shooter-ul este pornit; această comandă are prioritate peste bumpere. Eliberarea
comenzilor oprește feeder-ul, iar transferul revine la comanda bumperelor.
Transferul funcționează numai când este montat și activat.
Săgeata jos ținută apăsată după PLAY pornește doar intake-ul, în același sens și
la aceeași putere ca R1; la eliberare se oprește. R1/L1 au prioritate dacă sunt
apăsate simultan cu săgeata jos. Puterea intake-ului este înregistrată și reprodusă.
În INIT, săgeata jos încarcă în continuare poziția salvată din ultimul replay.
L3 resetează poziția; evenimentul este înregistrat și reprodus.

### R3: așteptare AprilTag în redarea cronologică

În recorder, fiecare apăsare R3 marchează un cadru cu `WaitForAprilTag=1`.
Conducerea și mecanismele continuă normal în timpul înregistrării. Ținerea
butonului apăsat produce un singur marcaj.

În replay, cadrele sunt executate o singură dată, în ordinea înregistrată.
La marcaj, drivetrain-ul se oprește cu BRAKE, iar intake-ul, transferul și
feeder-ul se opresc. Timpul înregistrării îngheață: pauza nu consumă cadrele următoare.
Camera caută un AprilTag proaspăt în pipeline-ul selectat după alianța și
poziția Y din cadru. Redarea continuă de la marcaj imediat după detectare sau
după maximum **3 secunde**, chiar dacă tag-ul/camera nu este disponibil.
Nu există alegere, sărire sau repetare adaptivă a segmentelor.

Shooter-ul păstrează starea pornit/oprit de dinaintea marcajului pe durata
pauzei. Când este pornit, turația continuă să fie recalculată din distanța
curentă și calibrarea actuală. Comanda cadrului marcat se aplică după reluare;
un marcaj în primul cadru nu pornește shooter-ul înainte de încheierea așteptării.
Marcajele nu sunt sărite dacă o iterație lentă depășește momentul lor sau finalul.

### Shooter

În Panels, graficele pot folosi seriile numerice `Shooter Desired Velocity`,
`Shooter Actual Velocity` și `Shooter Velocity Error`, toate în ticks/s.
Sunt actualizate în TeleOp, Recorder și Replay, inclusiv cu shooter-ul oprit.

Subsystem-ul controlează exclusiv motorul `shooter`. Recorderul salvează
`ShooterEnabled` și `ShooterTargetVelocity` (ticks/s). Replay folosește numai
starea pornit/oprit; viteza salvată rămâne pentru diagnostic. La fiecare
actualizare, viteza este recalculată din distanța live și punctele
`SHOOTER_DISTANCE_*_CM` / `SHOOTER_VELOCITY_*`, prin interpolare liniară între
puncte și limitare la valorile extreme în afara intervalului.

Distanța provine din poziția estimată a robotului și ținta selectată după alianță
și Y, inclusiv fără autoaim. `ON (REPLAY LIVE)` indică acest mod. Distanța sau
calibrarea invalidă opresc motorul. Dacă datele redevin valide în intervalul
înregistrat de pornire, calculul se reia automat, inclusiv în pauzele AprilTag.
Un cadru de oprire sau STOP anulează cererea de pornire.

### Adaptări față de FTC_TestRobot

Primele 21 de coloane urmează formatul referinței. `AimingAtBlue` identifică
alianța recorderului; comenzile A/B sunt păstrate ca date, fără să adauge funcții
care nu există în TeleOp-ul Biobuzz. Sunt adăugate opt coloane:
`IntakePower,TransferPower,AimPipeline,PoseReset,WaitForAprilTag,`
`ShooterEnabled,ShooterTargetVelocity,FeederPower`.
Noul CSV are **29 de coloane**. `WaitForAprilTag` este `0` pe cadrele normale
și `1` numai pe cadrul în care a fost apăsat R3.

Replay-ul folosește aceeași interpolare și aceiași coeficienți inițiali P/D din
referință; aceștia sunt declarați la începutul `ReplayOp.java`. Nu există un
controler de replay separat. Autoaim-ul folosește direct `DriveController`, cu
ținte după alianță, selecție automată după Y și Limelight cu revenire la odometrie.
Se păstrează corecția actuală de autoaim: când țintirea este activă, rotația
este comandată de ținta live în toate modurile de condus, fără a fi contrazisă
de orientarea înregistrată. Fără autoaim, se aplică rotația și corecția din replay.

Înregistrarea transferului urmează `Constants.TRANSFER_ENABLED`. Un CSV care comandă
transferul este refuzat atunci când transferul este dezactivat în cod.

Compatibilitatea înregistrărilor:

- 29 de coloane, cu `FeederPower` la final: formatul curent; feeder-ul urmează
  exact puterea semnată înregistrată.
- 28 de coloane, cu `WaitForAprilTag,ShooterEnabled,ShooterTargetVelocity`:
  compatibil; shooter-ul este redat, iar feeder-ul rămâne oprit.
- 26 de coloane, cu `WaitForAprilTag`: marcajele sunt păstrate, shooter-ul rămâne oprit.
- 25 de coloane: compatibil, fără așteptări și fără comenzi shooter.
- Alte formate de 29 de coloane sunt refuzate dacă antetul nu corespunde.
- Formatele cu `CheckpointId`, inclusiv cel de 28 de coloane introdus după
  merge: **trebuie reînregistrate**. Antetul lor este refuzat explicit, pentru
  a nu confunda checkpoint-urile adaptive cu marcajele AprilTag.
- Formatele vechi de 18 coloane și traseele FTC_TestRobot de 21 de coloane:
  trebuie reînregistrate pentru mecanismele Biobuzz.

Fiecare pereche concretă Recorder/Replay poate transmite constructorului propriul
nume fix de fișier, de exemplu `super(robot, true, "recorded_auto_1.csv")` și
`super(true, "recorded_auto_1.csv")`. Astfel fiecare auto are propriul OpMode și
propriul CSV; nu există sloturi selectate în INIT.

Recorderul verifică rândul înainte de scriere; o valoare nevalidă de la senzori
oprește înregistrarea cu `FAILED`, păstrând cadrele deja scrise. Replay-ul poate
ignora o singură ultimă linie incompletă sau numeric invalidă, numai dacă rămân
cel puțin două cadre valide. Afișează `Recording warning` și nu modifică fișierul
original. Lipsa unui newline după un ultim rând complet nu este o eroare.
Rândurile invalide din mijloc, mai multe rânduri stricate la final, ordinea
greșită a timpilor, alianța greșită și comenzile pentru un transfer dezactivat
blochează în continuare redarea.

TeleOp-urile și recorderele păstrează NextFTC și PsiKit, deja folosite de proiect.
Replay-ul are ciclul standard FTC `LinearOpMode`; bridge-ul PsiKit nu îl învelește.
În replay, cache-ul hub-urilor este pus în AUTO, inclusiv după un TeleOp care a
folosit cache MANUAL. Portul PsiKit rămâne 5801, separat de Limelight Proxy pe 5800.

### Verificare

```sh
./gradlew :TeamCode:testDebugUnitTest :TeamCode:assembleDebug
```

Testele verifică citirea fișierelor, compatibilitatea formatelor, ordinea cadrelor,
înghețarea timpului la marcaje, reluarea după detectare/timeout și marcajele de la
început/final sau depășite de o iterație lentă. Testele de integrare încarcă un
CSV și verifică viteza comandată motorului, folosirea stării pornit/oprit și
ignorarea vitezei salvate, inclusiv în pauze și la oprire. Testele Limelight
verifică prospețimea cadrelor și pipeline-ul.

Pe robot, înregistrează un traseu cu porniri/opriri shooter, schimbări de distanță
și un marcaj R3. La replay, verifică oprirea drivetrain-ului/intake-ului/transferului/feeder-ului
la marcaj, păstrarea stării shooter-ului și recalcularea vitezei live, apoi reluarea
după tag sau 3 s. Verifică și STOP în pauză: shooter-ul trebuie oprit și poziția
finală salvată. Precizia deplasării și aruncarea necesită validare fizică.

## TeamCode Module

Welcome!

This module, TeamCode, is the place where you will write/paste the code for your team's
robot controller App. This module is currently empty (a clean slate) but the
process for adding OpModes is straightforward.

## Creating your own OpModes

The easiest way to create your own OpMode is to copy a Sample OpMode and make it your own.

Sample opmodes exist in the FtcRobotController module.
To locate these samples, find the FtcRobotController module in the "Project/Android" tab.

Expand the following tree elements:
 FtcRobotController/java/org.firstinspires.ftc.robotcontroller/external/samples

### Naming of Samples

To gain a better understanding of how the samples are organized, and how to interpret the
naming system, it will help to understand the conventions that were used during their creation.

These conventions are described (in detail) in the sample_conventions.md file in this folder.

To summarize: A range of different samples classes will reside in the java/external/samples.
The class names will follow a naming convention which indicates the purpose of each class.
The prefix of the name will be one of the following:

Basic:  	This is a minimally functional OpMode used to illustrate the skeleton/structure
            of a particular style of OpMode.  These are bare bones examples.

Sensor:    	This is a Sample OpMode that shows how to use a specific sensor.
            It is not intended to drive a functioning robot, it is simply showing the minimal code
            required to read and display the sensor values.

Robot:	    This is a Sample OpMode that assumes a simple two-motor (differential) drive base.
            It may be used to provide a common baseline driving OpMode, or
            to demonstrate how a particular sensor or concept can be used to navigate.

Concept:	This is a sample OpMode that illustrates performing a specific function or concept.
            These may be complex, but their operation should be explained clearly in the comments,
            or the comments should reference an external doc, guide or tutorial.
            Each OpMode should try to only demonstrate a single concept so they are easy to
            locate based on their name.  These OpModes may not produce a drivable robot.

After the prefix, other conventions will apply:

* Sensor class names are constructed as:    Sensor - Company - Type
* Robot class names are constructed as:     Robot - Mode - Action - OpModetype
* Concept class names are constructed as:   Concept - Topic - OpModetype

Once you are familiar with the range of samples available, you can choose one to be the
basis for your own robot.  In all cases, the desired sample(s) needs to be copied into
your TeamCode module to be used.

This is done inside Android Studio directly, using the following steps:

 1) Locate the desired sample class in the Project/Android tree.

 2) Right click on the sample class and select "Copy"

 3) Expand the  TeamCode/java folder

 4) Right click on the org.firstinspires.ftc.teamcode folder and select "Paste"

 5) You will be prompted for a class name for the copy.
    Choose something meaningful based on the purpose of this class.
    Start with a capital letter, and remember that there may be more similar classes later.

Once your copy has been created, you should prepare it for use on your robot.
This is done by adjusting the OpMode's name, and enabling it to be displayed on the
Driver Station's OpMode list.

Each OpMode sample class begins with several lines of code like the ones shown below:

```
 @TeleOp(name="Template: Linear OpMode", group="Linear Opmode")
 @Disabled
```

The name that will appear on the driver station's "opmode list" is defined by the code:
 ``name="Template: Linear OpMode"``
You can change what appears between the quotes to better describe your opmode.
The "group=" portion of the code can be used to help organize your list of OpModes.

As shown, the current OpMode will NOT appear on the driver station's OpMode list because of the
  ``@Disabled`` annotation which has been included.
This line can simply be deleted , or commented out, to make the OpMode visible.



## ADVANCED Multi-Team App management:  Cloning the TeamCode Module

In some situations, you have multiple teams in your club and you want them to all share
a common code organization, with each being able to *see* the others code but each having
their own team module with their own code that they maintain themselves.

In this situation, you might wish to clone the TeamCode module, once for each of these teams.
Each of the clones would then appear along side each other in the Android Studio module list,
together with the FtcRobotController module (and the original TeamCode module).

Selective Team phones can then be programmed by selecting the desired Module from the pulldown list
prior to clicking to the green Run arrow.

Warning:  This is not for the inexperienced Software developer.
You will need to be comfortable with File manipulations and managing Android Studio Modules.
These changes are performed OUTSIDE of Android Studios, so close Android Studios before you do this.
 
Also.. Make a full project backup before you start this :)

To clone TeamCode, do the following:

Note: Some names start with "Team" and others start with "team".  This is intentional.

1)  Using your operating system file management tools, copy the whole "TeamCode"
    folder to a sibling folder with a corresponding new name, eg: "Team0417".

2)  In the new Team0417 folder, delete the TeamCode.iml file.

3)  the new Team0417 folder, rename the "src/main/java/org/firstinspires/ftc/teamcode" folder
    to a matching name with a lowercase 'team' eg:  "team0417".

4)  In the new Team0417/src/main folder, edit the "AndroidManifest.xml" file, change the line that contains
         package="org.firstinspires.ftc.teamcode"
    to be
         package="org.firstinspires.ftc.team0417"

5)  Add:    include ':Team0417' to the "/settings.gradle" file.
    
6)  Open up Android Studios and clean out any old files by using the menu to "Build/Clean Project""

## Record & replay — Biobuzz

### Debug motoare și hood din controller

OpMode-ul `Debug - Motors`, din grupul `KronBot`, afișează un meniu pe telefonul
Driver Station. Se poate configura și la INIT; motoarele rulează numai după PLAY.

| Comandă pe gamepad 1 | Acțiune |
| --- | --- |
| ↑ / ↓ | Selectează rândul: grup, putere/unghi sau unul dintre motoarele grupului. |
| ← / → pe rândul Grup | Alege unul dintre cele nouă grupuri, circular. |
| ← / → pe rândul Putere | Scade/crește puterea cu 5%, între 0% și 100%; inițial 10%. |
| ← / → pe rândul Unghi hood | Scade/crește unghiul cu 1°, inclusiv în timpul rulării cu X/A ținut apăsat. |
| ← pe rândul unui motor | Alege `REVERSE` numai pentru acel motor. |
| → pe rândul unui motor | Alege `FORWARD` numai pentru acel motor. |
| X pe PlayStation / A pe Xbox, ținut apăsat | Rulează grupul selectat. Eliberarea oprește motoarele și readuce hood-ul la neutru. |
| O pe PlayStation / B pe Xbox | Oprește rularea. |

Grupurile sunt, în ordine: drivetrain; intake + transfer; transfer; intake;
shooter; backspin; transfer + shooter + backspin;
transfer + shooter + backspin + hood + intake; hood. Sensul fiecărui motor se
păstrează când schimbi grupul în aceeași sesiune. Setările sunt temporare:
nu modifică `Constants` sau configurația permanentă a robotului. La STOP se
restabilesc direcțiile motoarelor de la intrarea în OpMode.

Navigarea între rânduri, schimbarea grupului, puterii sau sensurilor opresc
rularea. Eliberează X/A după aceste schimbări, apoi ține-l apăsat din nou
pentru a porni. Reglarea stânga/dreapta pe rândul `Unghi hood` se aplică live,
fără oprirea motoarelor sau revenirea la neutru cât timp X/A este ținut apăsat.
Dacă un motor din grup lipsește din
configurația FTC, întregul grup rămâne oprit, iar meniul indică motorul lipsă.
Celelalte grupuri pot fi testate.

Testul folosește `RUN_WITHOUT_ENCODER` și `setPower`, independent de calibrarea
shooter-ului, PIDF, cameră și localizare. Encoderul este citit doar pentru
feedback: putere comandată, ticks/s și poziție în ticks. Astfel poți verifica
dacă backspin-ul se rotește la putere directă. Puterea afișată este o comandă,
nu o măsurare electrică a alimentării motorului. La testarea drivetrain-ului,
toate cele patru motoare primesc aceeași putere, cu sensurile alese individual.

Grupul `Hood` controlează separat servo-ul pozițional numit `hood`; toate
motoarele rămân oprite. Unghiul selectat pornește de la
`SHOOTER_HOOD_NEUTRAL_ANGLE_DEG`. Pe rândul `Unghi hood`, fiecare apăsare
stânga/dreapta îl schimbă cu 1°; ținerea săgeții apăsate nu repetă modificarea.
Unghiul selectat se aplică după PLAY, numai cât ții apăsat X/A; modificările
stânga/dreapta pe rândul său sunt aplicate imediat, fără eliberarea X/A.
În INIT, la eliberarea X/A, O/B, navigarea între rânduri, schimbarea grupului
și STOP se comandă neutrul. Reglarea unghiului nu repornește mecanismul
după o oprire: după O/B sau navigare trebuie eliberat și apăsat din nou X/A.

Conversia în poziție FTC folosește aceleași `SHOOTER_HOOD_MIN_ANGLE_DEG` și
`SHOOTER_HOOD_MAX_ANGLE_DEG` ca shooter-ul. Sensul este preluat din
`SHOOTER_HOOD_REVERSED` la INIT. Telemetria arată unghiul selectat, unghiul
comandat, poziția FTC 0–1, intervalul și neutrul; acestea sunt comenzi, nu
măsurători ale unghiului fizic. Debug-ul nu salvează automat unghiul în
punctele de calibrare; copiază valorile alese în constantele shooter-ului.

Nu sunt necesare calibrarea distanțelor/vitezelor shooter-ului sau prezența
motoarelor pentru a testa hood-ul. Dacă servo-ul lipsește ori intervalul,
neutrul sau unghiul selectat sunt invalide, grupul `Hood` este blocat și
celelalte grupuri rămân utilizabile. Dacă intervalul/neutrul devine invalid,
servo-ul păstrează ultima comandă validă în loc să primească o comandă invalidă.

Grupul `Transfer + shooter + backspin + hood + intake` permite testarea aruncării cu
cele cinci mecanisme comandate împreună. Meniul are șapte rânduri, în ordine:
`Grup`, `Putere`, `Unghi hood`, sens transfer, sens shooter, sens backspin, sens intake.
Puterea se reglează în pași de 5% și este comună celor patru motoare; unghiul
hood-ului se reglează separat în pași de 1°. Sensul fiecărui motor poate fi
ales independent. X/A ținut apăsat pornește cele patru motoare și aplică
unghiul selectat. Celelalte motoare, inclusiv drivetrain-ul,
rămân oprite.

Cu rândul `Unghi hood` selectat, poți modifica unghiul în timp ce ții X/A
apăsat: transferul, shooter-ul, backspin-ul și intake-ul continuă să ruleze la puterea
selectată. Unghiul rămâne limitat la intervalul configurat.

Eliberarea X/A, O/B, navigarea între rânduri, schimbarea grupului, puterii sau
sensurilor și STOP opresc toate cele patru motoare și comandă neutrul hood-ului.
După navigare sau schimbarea puterii/sensurilor, eliberează și apasă din nou
X/A. Dacă lipsește oricare dintre cele
cinci mecanisme ori unghiul/neutrul/intervalul hood-ului este invalid,
întregul grup rămâne oprit. Testul folosește putere directă, fără PID de
viteză sau calculul automat al vitezei backspin-ului din transmisie; valorile
de putere nu sunt vitezele în ticks/s folosite în TeleOp normal.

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

În `utils/Constants.java`, completează independent cele două seturi:

| Recorder | X (inch) | Y (inch) | Orientare (grade) |
| --- | --- | --- | --- |
| Blue | `BLUE_RECORDER_START_X` | `BLUE_RECORDER_START_Y` | `BLUE_RECORDER_START_HEADING_DEG` |
| Red | `RED_RECORDER_START_X` | `RED_RECORDER_START_Y` | `RED_RECORDER_START_HEADING_DEG` |

Valorile inițiale pentru ambele culori sunt `(9, 9, 90°)`, aceeași origine ca în
recorderul vechi; înlocuiește-le cu pozițiile măsurate pe teren. Recorderul
citește constantele la INIT. Dacă le schimbi din Panels în timpul INIT,
apasă D-pad sus pentru a le reaplica. Conversia grade → radiani se face în cod.
Constantele generale `LEFT_START_X`, `RIGHT_START_X`, `START_Y` și
`START_HEADING_DEG` rămân pentru selecția manuală stânga/dreapta din driving.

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
R1/L1 țin intake-ul înainte/invers, iar eliberarea bumperelor îl oprește.
Transferul urmează bumperele numai când este montat și activat.
L3 resetează poziția; evenimentul este înregistrat și reprodus.

### R3: așteptare AprilTag în redarea cronologică

În recorder, fiecare apăsare R3 marchează un cadru cu `WaitForAprilTag=1`.
Conducerea și mecanismele continuă normal în timpul înregistrării. Ținerea
butonului apăsat produce un singur marcaj.

În replay, cadrele sunt executate o singură dată, în ordinea înregistrată.
La marcaj, drivetrain-ul se oprește cu BRAKE, iar intake-ul și transferul se
opresc. Timpul înregistrării îngheață: pauza nu consumă cadrele următoare.
Camera caută un AprilTag proaspăt în pipeline-ul selectat după alianța și
poziția Y din cadru. Redarea continuă de la marcaj imediat după detectare sau
după maximum **3 secunde**, chiar dacă tag-ul/camera nu este disponibil.
Nu există alegere, sărire sau repetare adaptivă a segmentelor.

Shooter-ul și backspin-ul păstrează starea pornit/oprit de dinaintea marcajului
pe durata pauzei. Când sunt pornite, turațiile ambelor motoare și unghiul
hood-ului continuă să fie recalculate din distanța curentă și calibrarea actuală.
Comenzile din cadrul marcat se aplică după reluare; un marcaj în primul cadru
nu pornește motoarele înainte de încheierea așteptării. Marcajele nu sunt
sărite nici dacă o iterație lentă depășește momentul lor sau finalul înregistrării.

### Shooter, backspin și hood

Recorderul salvează starea pornit/oprit și turațiile țintă ale ambelor motoare,
în ticks/s. În replay se folosește **numai `ShooterEnabled` pentru pornire și
oprire**. Turațiile din CSV sunt păstrate ca date de diagnostic și pentru
compatibilitatea formatului; nu comandă motoarele și nu se interpolează.
Schimbările pornit/oprit se aplică la cadrele lor, fără anticipare între cadre;
la un marcaj AprilTag, comanda cadrului marcat se aplică numai după așteptare.

Cât timp starea înregistrată este pornit, fiecare actualizare recalculează:

- turația shooter-ului din distanța curentă și punctele `SHOOTER_DISTANCE_*_CM` /
  `SHOOTER_VELOCITY_*`;
- turația backspin-ului din turația calculată a shooter-ului, diametrele roților
  și rapoartele actuale ale transmisiei;
- unghiul hood-ului din aceeași distanță și calibrarea actuală `SHOOTER_HOOD_*`.

Distanța provine din poziția estimată a robotului și coordonatele țintei
selectate pentru alianță și Y, ca în TeleOp. Calculul funcționează și când
rotația prin autoaim nu este activă. `Shooter status: ON (REPLAY LIVE)` indică
acest mod de lucru.

Cu distanță, calibrare sau transmisie invalidă, ambele motoare sunt oprite și
hood-ul revine la neutrul valid. Dacă datele redevin valide cât timp starea
înregistrată este încă pornit, calculul live se reia automat, inclusiv în timpul
pauzelor AprilTag. Un cadru cu oprire sau STOP anulează această stare: schimbarea
distanței nu mai repornește motoarele. Oprirea shooter-ului oprește ambele
motoare și aduce hood-ul la neutru.

Înregistrările existente cu `ShooterEnabled` rămân utilizabile; modificarea
calibrării turațiilor sau a transmisiei afectează acum și replay-ul lor, fără
reînregistrare. Intervalele de pornire și oprire rămân cele salvate în CSV.

### Adaptări față de FTC_TestRobot

Primele 21 de coloane urmează formatul referinței. `AimingAtBlue` identifică
alianța recorderului; comenzile A/B sunt păstrate ca date, fără să adauge funcții
care nu există în TeleOp-ul Biobuzz. Sunt adăugate opt coloane:
`IntakePower,TransferPower,AimPipeline,PoseReset,WaitForAprilTag,`
`ShooterEnabled,ShooterTargetVelocity,BackspinTargetVelocity`.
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

- 29 de coloane, cu `WaitForAprilTag`, shooter și backspin: formatul scris acum.
- 28 de coloane, cu `WaitForAprilTag,ShooterEnabled,ShooterTargetVelocity`:
  formatul de dinainte de merge; se folosește starea pornit/oprit, iar ambele
  turații și hood-ul se calculează live, ca pentru formatul de 29 de coloane.
- 26 de coloane, cu `WaitForAprilTag`: marcajele sunt păstrate; shooter-ul și
  backspin-ul rămân oprite, deoarece fișierul nu conține comenzile lor.
- 25 de coloane: compatibil, fără așteptări și fără comenzi shooter/backspin.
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
CSV și verifică turațiile comandate către ambele motoare și poziția servo-ului
hood, folosirea exclusivă a stării pornit/oprit din înregistrare și ignorarea
turațiilor salvate, inclusiv în timpul pauzelor și la oprire. Testele Limelight verifică
prospețimea cadrelor și pipeline-ul.

Pe robot, înregistrează un traseu nou cu pornirea/opririle shooter-ului,
backspin activ, schimbări de distanță pentru hood și un marcaj R3. La replay,
verifică oprirea drivetrain-ului/intake-ului/transferului la marcaj, păstrarea
stării pornit/oprit anterioare și recalcularea live a turațiilor și hood-ului,
apoi reluarea de la același moment după tag sau după 3 s
fără tag. Verifică și STOP în timpul pauzei: ambele motoare trebuie oprite,
hood-ul la neutru și poziția finală salvată. Precizia deplasării, calibrarea
unghiurilor și aruncarea trebuie validate fizic; testele JVM nu măsoară robotul.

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

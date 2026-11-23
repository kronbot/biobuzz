## Record & replay — Biobuzz

Implementarea urmează structura din `FTC_TestRobot`:

- `opmodes/teleop/RecorderOp.java`: moștenește clasa de condus, înregistrează direct
  CSV-ul și închide writer-ul la oprire.
- `opmodes/autonomous/ReplayOp.java`: `LinearOpMode` cu încărcare CSV, așteptare
  PLAY, bucla de interpolare/corecție din referință și oprire în `finally`.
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
2. Selectează poziția cu D-pad stânga/dreapta sau jos pentru ultima poziție salvată.
3. Apasă PLAY și condu. Verifică `Recording: ACTIVE`, calea și numărul de cadre.
   Eșantionarea țintește 20 ms; schimbările de mecanisme, autoaim, Triangle, L3 și R3
   sunt salvate imediat. Bufferul este golit cel puțin o dată la 0,5 s.
4. Apasă STOP. Writer-ul este închis și mesajul devine `SAVED` sau `FAILED`.
   Fișierul există deja; nu se folosește `.tmp` și nu se redenumește nimic.
5. Pune robotul în aceeași poziție fizică și orientare, apoi selectează replay-ul
   aceleiași alianțe. Verifică numărul de cadre și durata, apoi apasă PLAY.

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
X pornește shooter-ul, O îl oprește; viteza este ajustată automat după distanță.

### R3: punct de așteptare AprilTag în replay

În recorder, apasă R3 în locul din traseu unde autonomia trebuie să aștepte
confirmarea coșului. **În recorder conduci în continuare:** R3 salvează imediat
un marcaj și golește bufferul CSV. `AprilTag wait points` arată numărul marcajelor
scrise. Menținerea apăsată produce un singur punct; eliberează și apasă din nou
pentru alt punct. Marchează înaintea comenzilor care trebuie să aștepte coșul.

În replay, fiecare marcaj oprește deplasarea, rotația, autoaim-ul, intake-ul și
transferul înaintea executării comenzilor cadrului marcat. Shooter-ul păstrează
viteza comandată înaintea marcajului; comenzile sale din cadrul marcat se aplică
după reluare. Un marcaj inițial nu pornește shooter-ul înainte de reluare. Odometria și camera
continuă să fie actualizate. Follower-ul este oprit pe durata pauzei, pentru ca
nici corecțiile sale să nu comande motoarele; roțile sunt puse în modul BRAKE.

Pipeline-ul este ales după alianța înregistrării și Y-ul înregistrat la marcaj:
primul coș pentru `Y < 72`, al doilea pentru `Y >= 72`. Alegerea nu depinde de
activarea L2 sau de pipeline-ul rămas de la ultima utilizare a autoaim-ului.
Pipeline-urile trebuie configurate în Limelight pentru tag-urile coșurilor potrivite;
codul nu filtrează suplimentar după ID.

Robotul continuă la primul rezultat valid care conține AprilTag, aparține
pipeline-ului ales și are vechime între 0 și 100 ms. Un tag deja vizibil este
suficient; nu trebuie să dispară și să reapară. Cache-ul temporar de autoaim nu
poate debloca așteptarea. Dacă nu apare o detecție acceptată în **3 secunde**,
replay-ul continuă oricum, inclusiv comenzile de mecanisme înregistrate după R3.
Nu este adăugată o comandă nouă de tragere sau o condiție de aliniere.

Timpul traseului rămâne suspendat: un marcaj la secunda 5 urmat de o așteptare
de 3 secunde reia înregistrarea de la secunda 5, după aproximativ 8 secunde reale.
Fiecare marcaj are propriul timeout. Marcajele sunt procesate în ordine, inclusiv
la început/final și când o iterație întârzie. STOP întrerupe așteptarea fără reluare.
Telemetria afișează pipeline-ul, durata și rezultatul `TAG DETECTED` sau `TIMEOUT`.

### Adaptări față de FTC_TestRobot

Primele 21 de coloane urmează formatul referinței. `AimingAtBlue` identifică
alianța recorderului; coloanele istorice A/B păstrează apăsările X/O, dar replay-ul
folosește câmpurile explicite ale shooter-ului, fără reinterpretarea fișierelor vechi.
Sunt adăugate șapte coloane:
`IntakePower,TransferPower,AimPipeline,PoseReset,WaitForAprilTag,ShooterEnabled,ShooterTargetVelocity`.
`WaitForAprilTag` este `1` numai în cadrul apăsării R3, altfel `0`.

Replay-ul folosește aceeași interpolare și aceiași coeficienți inițiali P/D din
referință; aceștia sunt declarați la începutul `ReplayOp.java`. Nu există un
controler de replay separat. Autoaim-ul folosește direct `DriveController`, cu
ținte după alianță, selecție automată după Y și Limelight cu revenire la odometrie.

Pe robotul actual, `Constants.TRANSFER_ENABLED = false`, deoarece motorul nu este
montat. Când îl montezi, configurează numele `transfer` și activează opțiunea
înainte de INIT. Un CSV care comandă transferul este refuzat dacă acesta este
oprit din configurația codului.

Fișierele vechi de 18 coloane din implementarea anterioară trebuie reînregistrate;
nu sunt interpretate ca noul format de 28 de coloane. Și traseele de 21 de coloane
din FTC_TestRobot trebuie reînregistrate pentru mecanismele Biobuzz.
Fișierele Biobuzz de 25 și 26 de coloane rămân compatibile, cu shooter-ul oprit.
Cele de 25 de coloane nu au puncte de așteptare. Antetul și lățimea rândurilor
trebuie să corespundă aceluiași format; recorderul scrie întotdeauna 28 de coloane.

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

Testele verifică citirea fișierelor reale, ambele formate CSV, ordinea cadrelor,
datele invalide, alegerea alianței și transferul opțional. Testele cu timp simulat
verifică suspendarea timpului, detecția imediată/întârziată, timeout-ul de 3 secunde
și marcajele multiple, inclusiv la început/final și în iterații întârziate.
Testele Limelight verifică pipeline-ul, prezența fiducialelor și vechimea rezultatelor.

Pe robot, verifică pentru ambele alianțe oprirea tuturor motoarelor la marcaj,
relansarea când apare tag-ul corect, continuarea după 3 secunde fără tag și STOP
în timpul așteptării. Verifică și alegerea ambelor coșuri, cu și fără L2 activ în
înregistrare. Precizia pe teren se verifică pe robot; compilarea și testele JVM
nu pot confirma odometria sau alunecarea.

## Shooter: viteză PIDF și calibrare

Configurează două motoare de același tip în FTC, numite `shooter` și `backspin`,
cu encoderele conectate. Ambele folosesc `RUN_USING_ENCODER` și `setVelocity()` în **ticks/s**.
Bucla PIDF rulează pe hub: eroarea de viteză cere accelerare la pornire și corecție
atunci când o minge încetinește roata. Performanța depinde de motor, alimentare și
reglaj; nu este garantată de simpla activare a modului cu encoder.

**X pornește și memorează starea**, fără menținerea butonului. **O oprește** și are
prioritate față de X. Comenzile pornesc/opresc simultan shooter-ul și backspin-ul.
STOP, finalul replay-ului și erorile opresc comenzile ambelor motoare.
La oprire motoarele sunt în `FLOAT`: roțile continuă să se învârtă din inerție.
Alimentarea mingilor prin intake/transfer rămâne comandată de bumpere.

### Backspin: diametre și transmisie

`SHOOTER_WHEEL_DIAMETER_CM = 6` și `BACKSPIN_WHEEL_DIAMETER_CM = 2.5`
sunt diametrele roților. Pentru viteze periferice egale, controlerul calculează:

`backspin ticks/s = shooter ticks/s × (6 / 2.5) × (BACKSPIN_GEAR_RATIO / SHOOTER_GEAR_RATIO)`

Ambele rapoarte sunt definite ca **rotații ale motorului pentru o rotație a roții**.
Valoarea inițială `1` presupune transmisie 1:1. De exemplu, o transmisie care face
roata să se rotească de două ori la o rotație a motorului are raportul `0.5`.
Cu ambele rapoarte `1`, la 1000 ticks/s pentru shooter se cer 2400 ticks/s pentru
backspin. Formula în ticks/s presupune același tip de motor și encoder configurat
pentru ambele motoare. Actualizează rapoartele după modificarea mecanică a transmisiei;
rapoartele și diametrele sunt citite la fiecare actualizare. Valori nefinite sau
nepozitive ori o viteză calculată invalidă opresc ambele motoare.

`BACKSPIN_REVERSED = true` inversează sensul backspin-ului la INIT. Verifică montajul:
suprafețele ambelor roți care ating mingea trebuie să se deplaseze spre ieșire.
Dacă transmisia/montajul inversează deja sensul, schimbă valoarea și repetă INIT.
Vitezele afișate sunt pozitive în sensul configurat al fiecărui motor.

Vitezele periferice egale sunt punctul de pornire pentru anularea spinului;
alunecarea și deformarea roților cer verificare practică. Controlerul nu verifică
limita de turație a motorului: transmisia trebuie să permită viteza cerută.
Telemetria și logurile PsiKit includ viteza cerută/măsurată, eroarea și puterea
backspin-ului. Reglajul PIDF este separat prin `BACKSPIN_CUSTOM_PIDF_ENABLED` și
`BACKSPIN_KP/KI/KD/KF`, cu aceleași reguli de validare și aplicare la INIT ca la shooter.

### Cele trei puncte din Constants

| Distanță | Viteză țintă |
| --- | --- |
| `SHOOTER_DISTANCE_1_CM = 100` | `SHOOTER_VELOCITY_1 = 0` |
| `SHOOTER_DISTANCE_2_CM = 200` | `SHOOTER_VELOCITY_2 = 0` |
| `SHOOTER_DISTANCE_3_CM = 300` | `SHOOTER_VELOCITY_3 = 0` |

Valorile zero sunt intenționat necalibrate: shooter-ul nu pornește până când toate
cele trei viteze sunt finite și pozitive, iar distanțele finite, nenegative și strict
crescătoare. Completează viteze potrivite motorului și transmisiei, apoi ajustează
fiecare punct prin probe la distanța respectivă. Sunt ticks ai encoderului motorului,
nu rotații ale roții. Conversia din RPM ale motorului este
`ticks/s = RPM × ticks_per_motor_revolution / 60`; pentru RPM ale roții trebuie
inclus și raportul transmisiei.

Distanța este cea plană de la poziția robotului la coșul selectat automat după Y,
folosind coordonatele alianței și conversia inch × 2,54. Funcționează și fără L2.
Între puncte se interpolează liniar. De exemplu, dacă setezi 1000 ticks/s la 100 cm
și 1500 ticks/s la 200 cm, la 150 cm comanda devine 1250 ticks/s. Sub/peste capetele
tabelului se folosește viteza primului/ultimului punct. Aceste numere sunt exemple,
nu valori calibrate pentru robot.

O poziție/țintă invalidă sau o calibrare invalidă anulează pornirea. După remediere,
apasă din nou X. Telemetria afișează cauza, distanța, viteza cerută/măsurată, eroarea
și puterea; aceleași date sunt înregistrate prin PsiKit în TeleOp/Recorder.

### Reglarea PIDF

Inițial, `SHOOTER_CUSTOM_PIDF_ENABLED = false` păstrează coeficienții impliciți ai
motorului configurat în FTC. Pentru reglaj personalizat, completează
`SHOOTER_KP`, `SHOOTER_KI`, `SHOOTER_KD`, `SHOOTER_KF` cu valori finite,
nenegative și activează opțiunea **înainte de INIT**. Coeficienții sunt aplicați la
INIT; modificarea lor cere STOP și un nou INIT. Zerourile inițiale nu reprezintă
un reglaj personalizat funcțional.

Verifică întâi sensul motorului și citirea encoderului. Reglează F pentru apropierea
de viteza cerută în regim stabil, apoi P pentru recuperare fără oscilații; adaugă
I/D numai dacă măsurătorile justifică acest lucru. Verifică timpul de accelerare,
viteza stabilă, recuperarea după lansări și comportamentul la tensiuni diferite.

### Shooter în recorder/replay

`ShooterEnabled` este strict 0/1. `ShooterTargetVelocity` este pozitiv și finit când
este pornit, zero când este oprit. Pornirea/oprirea forțează înregistrarea imediată;
actualizările de viteză după distanță folosesc intervalul normal de 20 ms.

Replay-ul folosește viteza comandată înregistrată, independent de calibrarea curentă
a distanțelor. PIDF-ul curent menține acea viteză; nu se reproduce puterea variabilă
și nu se aplică suplimentar compensarea de tensiune a transmisiei robotului.
Backspin-ul se calculează din viteza înregistrată a shooter-ului și din diametrele/
rapoartele curente; nu adaugă coloane CSV. Schimbarea transmisiei/configurației
schimbă astfel viteza motorului de backspin și pentru înregistrările existente.
Viteza se interpolează numai între două cadre pornite, fără a anticipa pornirea,
oprirea, resetarea poziției sau un marcaj R3. În pauzele R3, hub-ul continuă PIDF-ul
la viteza anterioară; intake-ul și transferul sunt oprite.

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

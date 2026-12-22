# Plateforme de mesures robotisée : UR5 en soufflerie

Interface Python (PyQt6) pour piloter un robot **UR5** et acquérir les forces et moments d'une **loadcell** 6 axes lors d'essais en soufflerie. Le logiciel permet de :

- contrôler le robot via RTDE (`ur_rtde`) : connexion, jog, suivi de trajectoire ;
- lire la loadcell en direct et compenser la gravité selon l'orientation ;
- mesurer l'inertie et le centre de masse d'un objet ;
- réaliser des mesures de tangage, de lacet et de roulis en soufflerie et calculer les coefficients aérodynamiques ;
- enregistrer les mesures en CSV et les traiter dans la page *Processing*.

## Table des matières

1. [Consignes de sécurité](#consignes-de-sécurité)
2. [Installation du logiciel](#installation-du-logiciel)
   - [Prérequis](#prérequis)
   - [1. Installer uv](#1-installer-uv)
   - [2. Récupérer le fichier `.whl`](#2-récupérer-le-fichier-whl)
   - [3. Installer le programme](#3-installer-le-programme)
   - [4. Lancer le programme](#4-lancer-le-programme)
3. [Description de l'interface graphique](#description-de-linterface-graphique)
   - [Connexion](#connexion)
   - [Jog](#jog)
   - [Loadcell](#loadcell)
   - [Teach TCP](#teach-tcp)
   - [Trajectory](#trajectory)
   - [Processing](#processing)
4. [Guide de démarrage de la plateforme](#guide-de-démarrage-de-la-plateforme)
   - [1. Configurer l'adresse IP de l'ordinateur](#1-configurer-ladresse-ip-de-lordinateur)
   - [2. Branchement](#2-branchement)
   - [3. Démarrage du UR5](#3-démarrage-du-ur5)
   - [3.1. Mettre le robot en mode Remote](#31-mettre-le-robot-en-mode-remote-sil-ne-lest-pas-déjà)
   - [4. Lancer l'application](#4-lancer-lapplication)
   - [5. Calibration à vide](#5-calibration-à-vide)
   - [6. Calibration avec le modèle](#6-calibration-avec-le-modèle)
5. [Prise de mesures](#prise-de-mesures)
   - [Enregistrement des données](#enregistrement-des-données)
   - [Mesure d'inertie](#mesure-dinertie)
   - [Mesures de tangage, de lacet et de roulis](#mesures-de-tangage-de-lacet-et-de-roulis)
6. [Traitement des mesures](#traitement-des-mesures)
7. [Mise à jour et désinstallation](#mise-à-jour-et-désinstallation)
8. [Dépannage](#dépannage)
9. [Développement](#développement)
   - [Mise en place](#mise-en-place)
   - [Tests](#tests)
   - [Vérifications obligatoires](#vérifications-obligatoires)
   - [Conventions](#conventions)
   - [Threads](#threads)
10. [Auteur](#auteur)

---

## Consignes de sécurité

- Repérer le **bouton d'arrêt d'urgence** avant la mise en marche et le garder à portée de main.
- **Superviser le robot en continu** dès qu'il est sous tension.
- Rester **hors de portée du bras** pendant ses mouvements.
- Garder la **soufflerie arrêtée** pendant le démarrage, la calibration et l'installation du modèle.
- Le modèle ne doit **jamais toucher le robot**. Suivre chaque mouvement et être prêt à appuyer sur l'arrêt d'urgence.

---

## Installation du logiciel

### Prérequis

- Windows, macOS ou Linux
- [**uv**](https://docs.astral.sh/uv/) (gestionnaire Python). Il télécharge lui-même la bonne version de Python et crée l'environnement : il n'est pas nécessaire d'installer Python au préalable.

### 1. Installer uv


Il est également possible d'executer le programme sans uv. Pour se faire vous devrez télécharger tous le dossier ur5-plateforme et exécuter le fichier main.py. Installer les librairie nécessaire. **Important** : le programme utilise Python 3.12, la version la plus récente prise en charge par `ur_rtde` (client Python de communication avec le robot UR5).

**Windows (PowerShell)** :

```powershell
powershell -ExecutionPolicy ByPass -c "irm https://astral.sh/uv/install.ps1 | iex"
```

**macOS / Linux** :

```bash
curl -LsSf https://astral.sh/uv/install.sh | sh
```

Fermer puis rouvrir le terminal, puis vérifier :

```bash
uv --version
```

### 2. Récupérer le fichier `.whl`

sur la page GitHub du dépôt, cliquer sur le fichier `ur5_plateform-0.1.0-py3-none-any.whl`, puis sur **Download raw file**.

> Ne pas renommer le fichier.

### 3. Installer le programme

Depuis le dossier qui contient le `.whl` ouvrir un terminal et exécuter la commande suivante :

```bash
uv tool install ./ur5_plateform-0.1.0-py3-none-any.whl
```
si vous avez cette erreur lors du téléchargement :
```bash
DCMAKE_BUILD_TYPE=Release'] returned non-zero exit status 1.
 
hint: `ur-rtde` (v1.6.6) was included because `ur5-plateform` (v0.1.0) depends on `ur-rtde`
 
hint: Build failures usually indicate a problem with the package or the build environment
```
Essayer cette commande à la place : 
```bash
uv tool install --python 3.12 ./ur5_plateform-0.1.0-py3-none-any.whl
```

uv crée un environnement isolé et installe toutes les dépendances.

### 4. Lancer le programme

```bash
uv run --python 3.12 ur5-plateform
```

Si la commande n'est pas reconnue, exécuter une fois `uv tool update-shell`, puis rouvrir le terminal.

**Alternative sans installation permanente** (environnement temporaire) :

```bash
uvx --from ./ur5_plateform-0.1.0-py3-none-any.whl <NOM_DE_LA_COMMANDE>
```

---

## Description de l'interface graphique

L'interface graphique se décompose en six pages : **Connexion**, **Jog**, **Loadcell**, **Teach TCP**, **Trajectory** et **Processing**.

Voici une description détaillée de ce que chaque page permet de faire.

### Connexion

La page de connexion sert uniquement à entrer l'adresse IP du robot et à s'y connecter en appuyant sur le bouton **Se connecter**.

<p align="center">
<img width="956" alt="Page Connexion" src="Photo/Connexion.png" />
</p>

> **Note :** Si la connexion avec le robot est perdue, vous serez automatiquement redirigé vers cette page afin de tenter de vous reconnecter.


### Jog

La page Jog permet de contrôler le robot et de visualiser sa position dans l'espace.

<p align="center">
<img width="662" alt="Page Jog" src="Photo/Jog.png" />
</p>

1. Accéder à la page Connexion
2. Accéder à la page Jog
3. Accéder à la page Loadcell
4. Accéder à la page Teach TCP
5. Accéder à la page Trajectory
6. Accéder à la page Processing
7. **Sélection du TCP** : permet de choisir le Tool Center Point (TCP) utilisé par le robot. C'est le point autour duquel le robot se déplace, et la position de référence affichée dans la section *Lecture live*.
8. **Choix du repère** : permet de choisir le repère de déplacement du point de référence. Vous pouvez sélectionner le repère de base du robot (fixe) ou le repère TCP (qui se déplace avec l'outil).
9. **Mode de déplacement** : permet de contrôler le robot en mode position (par intervalle de distance) ou en mode vitesse (le robot accélère jusqu'à atteindre la vitesse cible).
10. **Home** : fait aller le robot à sa position Home.
11. **Vitesses** : permet d'ajuster la vitesse cible pour les mouvements linéaires (vitesse du TCP) ainsi que la vitesse maximale des articulations (mouvements en joint).
12. **Onglet TCP** : permet de contrôler le robot par rapport à son TCP.
13. **Onglet Joint** : permet de contrôler chacune des articulations du robot individuellement.
14. **Onglet FreeHand** : permet de déplacer les articulations du robot directement à la main. Une fois le mode activé, n'oubliez pas de rappuyer sur le bouton pour y mettre fin lorsque vous avez terminé.
15. **Onglet Go To** : permet de contrôler le bras en position. Le robot positionne son TCP au point entré en `x, y, z, rx, ry, rz`.
    - Le bouton **Capturer la pose actuelle** permet de récupérer la position courante du robot.
    - Appuyez sur **Go To** pour déplacer le robot vers le point entré.
    - Les distances sont en **mètres** et les rotations en **radians**.
16. **Bouton de commande** : permet de contrôler le robot selon l'onglet sélectionné (TCP ou Joint).
17. **Angles des joints** : affiche la position angulaire de chaque joint du robot par rapport à sa limite physique.
18. **Position du TCP** : affiche en direct la position du TCP ainsi que son orientation (en radians).
19. **Orientation relative du TCP** : affiche l'orientation du TCP (en degrés) par rapport à un point de référence prédéfini.
    - Le bouton **Tarer** permet de modifier ce point de référence.
    - Le bouton **Réinitialiser** permet de revenir au point de référence d'origine.

### Loadcell

Cette page permet de visualiser les forces et moments, de calibrer la loadcell, d'exécuter des séquences de mesures automatisées (inertie, tangage, roulis et lacet) et d'enregistrer les données.

<p align="center">
<img width="661" alt="Page Loadcell" src="Photo/Loadcell.png" />
</p>

1. **Connexion** : bouton de connexion à la loadcell.
2. **Données en direct** : affiche les valeurs chiffrées des forces et moments en temps réel.
3. **Filtre passe-bas** : applique un filtre passe-bas sur l'affichage des données uniquement, et non sur l'enregistrement.
4. **Calibration** : lance la calibration de la loadcell.
5. **Paramètres de la loadcell** : ouvre une page de paramètres qui permet de :
    - appliquer manuellement un décalage de force ou de moment sur la loadcell en entrant des valeurs de forces et moments ;
    - afficher la position du centre de masse identifié lors de la calibration ;
    - changer le point de référence des forces et moments (affichés et enregistrés) : vous pouvez sélectionner l'origine de la loadcell, le centre de masse ou un point personnalisé.
6. **Inertie** : lance une séquence de mouvement pour mesurer l'inertie.
7. **Tangage** : lance une séquence de mouvement pour effectuer une mesure de tangage.
8. **Roulis** : lance une séquence de mouvement pour effectuer une mesure de roulis.
9. **Lacet** : lance une séquence de mouvement pour effectuer une mesure de lacet.
10. **Paramètres des séquences** : permet d'ajuster l'angle de départ et l'angle d'arrivée des mesures de tangage, de lacet et de roulis, ainsi que l'intervalle d'incrémentation. Appuyez sur **Apply** pour prendre en compte les modifications.
11. **Enregistrement CSV** : permet d'enregistrer les données dans un fichier CSV, à la fréquence du capteur (1000 Hz, une ligne par échantillon). Démarrez l'enregistrement avant les mesures, puis rappuyez sur le bouton pour l'arrêter.
> **Important :** démarrez toujours l'enregistrement des données avant de lancer une séquence. Pour les mesures de tangage, de roulis et de lacet, démarrez également la soufflerie.
12. **Graphique en direct** : permet d'afficher les données en temps réel sous forme de graphique. Vous pouvez afficher ou masquer chaque courbe à l'aide des cases à cocher situées à gauche, dans l'onglet **Live data**.

### Teach TCP

Cette page permet d'ajouter un nouveau TCP en entrant manuellement sa position `x, y, z` et son orientation `rx, ry, rz`. Le nouveau point est un décalage par rapport au TCP par défaut du robot, qui correspond au bout de l'effecteur.

<p align="center">
<img width="663" alt="Page Teach TCP" src="Photo/Teach%20TCP.png" />
</p>


1. **Saisie du TCP** : permet d'entrer la position `x, y, z` et l'orientation `rx, ry, rz` du nouveau TCP. Le décalage est défini par rapport au repère TCP par défaut du robot, situé au centre de l'effecteur.
2. **Ajouter** : ajoute le TCP entré au point 1.
3. **Enregistrer** : permet d'enregistrer vos TCP dans un fichier CSV.
4. **Charger** : permet de charger un TCP enregistré précédemment dans un fichier CSV.

### Trajectory

Cette page permet d'enregistrer des points et de naviguer le robot entre ceux-ci.

<p align="center">
<img width="661" alt="Page Trajectory" src="Photo/Trajectory.png" />
</p>

1. **Ouvrir** : permet d'ouvrir un fichier CSV de points enregistré précédemment.
2. **Point suivant** : déplace le robot vers le point suivant de la liste affichée au point 6.
3. **Ajouter un point** : ajoute à la liste la position actuelle du TCP du robot.
4. **Enregistrer** : permet d'enregistrer dans un fichier CSV la liste de points actuellement chargée (point 6).
5. **Vitesse de déplacement** : permet de modifier la vitesse de déplacement du robot.
    - Ce type de mouvement s'effectue en mode joints : la vitesse entrée ici limite l'articulation qui bouge le plus rapidement à la vitesse spécifiée.
    - **Important :** appuyez sur le bouton **Appliquer** après avoir modifié la vitesse.
6. **Liste de points** : affiche la liste des points ainsi que le point actuellement occupé par le robot.


### Processing

Cette page permet de traiter les données de la loadcell enregistrées précédemment dans des fichiers CSV. Elle permet de calculer la matrice d'inertie ainsi que les coefficients aérodynamiques. L'option de filtrer seulement les données est également disponible.

<p align="center">
<img width="647" alt="Page Processing" src="Photo/Processing.png" />
</p>

#### Paramètres

1. **Fichier** : sélectionne le fichier CSV enregistré.
2. **Vitesse du vent** : vitesse du vent lors des mesures.
3. **Masse volumique de l'air** : masse volumique de l'air lors des tests.
4. **Surface alaire** : surface alaire du modèle utilisé.
5. **Corde moyenne** : corde moyenne du modèle utilisé.
6. **Envergure** : envergure du modèle utilisé.
> **Note :** les points 2 à 6 influencent seulement le calcul des coefficients aérodynamiques.

7. **Confirmer** : confirme les modifications avant de traiter le fichier CSV.
8. **Matrice d'inertie** : calcule la matrice d'inertie à partir du fichier généré par la mesure automatisée d'inertie. Voir la section [Mesure d'inertie](#mesure-dinertie) pour plus de détails.
9. **Coefficients aérodynamiques** : calcule les coefficients aérodynamiques du modèle à partir du fichier généré par les mesures automatisées de tangage, de lacet et de roulis. Voir la section [Mesures de tangage, de lacet et de roulis](#mesures-de-tangage-de-lacet-et-de-roulis) pour plus de détails.
10. **Filtrage seul** : génère un nouveau fichier CSV contenant les données de la loadcell filtrées. Voir la section [Traitement des mesures](#traitement-des-mesures) pour plus de détails.

---

## Guide de démarrage de la plateforme

Suivre ces étapes dans l'ordre à chaque session.

### 1. Configurer l'adresse IP de l'ordinateur

L'ordinateur doit être sur le même sous-réseau que le robot et la loadcell (`192.168.88.xx`).

| Paramètre | Valeur |
|-----------|--------|
| Adresse IP de l'ordinateur | `192.168.88.xx` |
| Masque de sous-réseau | `255.255.255.0` |
| Adresse IP du robot UR5 | `192.168.88.24` |
| Adresse IP de la loadcell | `192.168.88.108` |

Sous Windows :
1. Ouvrir le **Panneau de configuration**.
2. Aller dans **Réseau et Internet**, puis **Centre Réseau et partage**.
3. Cliquer sur la connexion **Ethernet**.
4. Ouvrir les propriétés du **protocole Internet version 4 (TCP/IPv4)** et saisir l'adresse IP ci-dessus et modifier le masque de sous-réseau.
5. Enregistrer les modifications.

   Voir tutoriel pour modifier l'adresse IP de votre ordinateur : [Modifier Adresse IP](https://support.sasktel.com/app/answers/detail/a_id/26465/~/setting-up-static-ip-in-windows-10-and-11 )

### 2. Branchement

- Vérifier que le **robot**, le **commutateur (switch) Ethernet** et la **loadcell** sont branchés au mur.
- Brancher l'**ordinateur au commutateur** avec l'adaptateur USB-C ou USB, dans un port haute vitesse permettant **1 Gbit/s**.

### 3. Démarrage du UR5

1. Appuyer sur le bouton d'alimentation du teach pendant et attendre la fin de l'allumage.
2. Appuyer sur le bouton en bas à gauche de l'écran, puis terminer l'initialisation du robot en appuyant sur **ON** et puis sur **START**.

Voici l'interface une fois le robot correctement démarré :
<p align="center">
<img width="1000" alt="Interface du robot en mode Remote Control" src="Photo/Démarrage_robot.jpg" />
</p>

4. Dans un terminal, vérifier la communication :

   ```bash
   ping 192.168.88.24
   ```

   Si le robot répond, la connexion réseau fonctionne. Sinon, vérifier l'adresse IP de l'ordinateur et les câbles.
### 3.1. Mettre le robot en mode Remote s'il ne l'est pas déjà
 
Tant que le robot n'est pas en mode **Remote Control**, l'application ne peut pas le piloter : la connexion échoue ou les commandes de mouvement sont refusées.
 Voici l'interface lorsque le robot est en mode Remot Control : 
<p align="center">
<img width="1000" alt="Interface du robot en mode Remote Control" src="Photo/Remote_Control.jpg" />
</p>

1. Sur le teach pendant, ouvrir le menu (☰, en haut à droite) puis **Paramètres** → **Système** → **Remote Control**, et cliquer sur **Activer** (à faire une seule fois, l'option reste activée).
2. Revenir à l'écran principal, puis cliquer sur l'**icône de profil en haut à droite** et choisir **Remote Control** (au lieu de *Local*).
3. Vérifier que l'indicateur en haut à droite affiche bien **Remote Control** avant de lancer l'application.

Voir tutoriel au besoin : [UR5 Remote Control](https://robodk.com/doc/fr/Robots-Universal-Robots-Comment-autoriser-contr%C3%B4le-distance-URe.html)

Une fois le robot en mode Remote :
 
- le robot n'est plus pilotable depuis le teach pendant (onglet de déplacement et lancement de programmes désactivés) : tout passe par l'application ;
- le **bouton d'arrêt d'urgence reste actif** et doit toujours rester à portée de main ;
- pour reprendre la main depuis le teach pendant, repasser en mode **Local** via la même icône.
 
### 4. Lancer l'application

1. Lancer l'application (voir [Lancer le programme](#4-lancer-le-programme)).
2. Dans la page de connexion, appuyer sur <kbd>Connexion</kbd>. Si la connexion réussit, la page **Jog** s'affiche.
3. Ouvrir la page **Loadcell** et se connecter avec le bouton <kbd>Login</kbd>.

### 5. Calibration à vide

Le robot bouge pendant la calibration. Le modèle ne doit **pas** être installé, et la zone autour du bras doit être dégagée.

1. Dans la page **Loadcell**, appuyer sur <kbd>Calibrer</kbd>.
2. Surveiller le robot jusqu'au message demandant d'installer le modèle.

### 6. Calibration avec le modèle
   **Attention**, le modèle ne doit jamais toucher le robot. Suivre chaque mouvement et être prêt à appuyer sur l'arrêt d'urgence.
1. S'assurer que le robot est **immobile** avant de s'en approcher.
2. Fixer le modèle sur le robot à l'aide du **support de caméra**, nez vers la soufflerie.
3. Vérifier que le modèle est bien serré, puis s'éloigner du robot.
4. Lancer la séquence de calibration avec le modèle.

   Voici à quoi devrait ressembler l'interface une fois calibré :
<p align="center">
<img width="958" alt="Interface Loadcell après calibration" src="Photo/Lodacell_calibré.png" />
</p>
---

## Prise de mesures

Une fois la calibration terminée, le système est prêt pour les mesures : inertie, tangage, lacet et roulis.
 
Les valeurs enregistrées par le fichier CSV sont selon le référentiel de base du robot :

<p align="center">
<img width="281" alt="Référentiel de base du robot" src="Photo/R%C3%A9f%C3%A9rentiel.png" />
</p>

Le référentiel du TCP est aligné avec celui de la loadcell. Il est situé automatiquement au centre de masse après la calibration et est rotationné de +pi/2 autour de Z (Y à ggauche, X avant et Z Haut). 

### Enregistrement des données
Avant chaque prise de mesures, il est important d'enregistrer les données :
1. Appuyer sur <kbd>Enregistrer CSV</kbd>, en bas à gauche de l'écran.
2. Choisir un dossier et nommer le fichier.
3. Une fois terminé avec les mesures, rappuyer sur le bouton en bas à gauche pour arrêter l'enregistrement

Pour la **mesures des coefficient aérodynamique**, il est important de démarrer la soufflerie à la vitesse désirée avant d'enregistrer les données.


### Mesure d'inertie

#### Conditions de départ

- Le guide de démarrage a été suivi **en entier**.
- L'objet mesuré est celui qui a servi à la calibration. La rotation se fait autour du **centre de gravité (CoG) calculé pendant cette calibration**. Si l'objet ou sa fixation change, **refaire la calibration**.
- La soufflerie est arrêtée.
- La zone autour du bras est dégagée et l'arrêt d'urgence est à portée de main.

#### Étape 1 : vérifier la trajectoire à basse vitesse

1. Appuyer sur le bouton <kbd>Inertie</kbd>.
2. Entrer une vitesse angulaire de **0,1 rad/s** et une accélération angulaire de **0,1 rad/s²**.
3. Lancer la mesure et surveiller **toute** la trajectoire. Ni le robot ni le modèle ne doivent entrer en contact. En cas de risque de contact, appuyer sur l'arrêt d'urgence.

Ne passer à l'étape suivante que si la trajectoire complète s'est déroulée sans problème.

#### Étape 2 : prise de mesure

1. Appuyer sur **Enregistrer CSV**, en bas à gauche de l'écran.
2. Choisir un dossier et nommer le fichier.
3. Appuyer sur <kbd>Inertie</kbd> et entrer une vitesse et une accélération angulaires plus élevées (**entre 1 et 3 rad/s**). Les augmenter progressivement au besoin si l'inertie n'est pas bien détectée.
4. Surveiller le robot et le modèle pendant toute la mesure.
5. Une fois la mesure terminée, **arrêter l'enregistrement**.

#### Étape 3 : traitement

Le fichier CSV enregistré peut être traité dans la page **Processing**.
1. Ouvrir la page Processing.
2. Sélectionner le fichier enregistrés avec le bouton <kbd>Parcourir...</kbd> en haut à droite.
3. Appuyer sur le bouton <kbd>Analyse d'inertie</kbd>.
4. Les données serons enregistrées dans le même dossier que le fichier sélectionné.

#### Étape 4 : interprétation des résultats

Les fichiers suivants sont enregistrés dans le même dossier que le CSV traité :

- `*_inertie_resultats.txt` : résumé numérique de l'identification (matrice d'inertie, moments et axes principaux, R², RMSE, rang et conditionnement) ;
- `*_inertie_matrice.png` : la matrice d'inertie au centre de masse, exprimée dans le repère du TCP, avec les moments principaux et les indicateurs de qualité ;
- `*_inertie_mesure_vs_modele.png` : moments mesurés (filtrés) comparés aux moments prédits par le modèle, pour Mx, My et Mz ;
- `*_inertie_brut_vs_filtre.png` : moments bruts et filtrés de la loadcell pendant toute la mesure ;
- `*_inertie_cinematique.png` : vitesses et accélérations angulaires du TCP ;
- `*_inertie_vitesses_lineaires.png` : vitesses linéaires du TCP.

**1. Vérifier que la mesure est exploitable**

- Dans `inertie_cinematique`, on doit voir une série d'oscillations successives autour de chacun des trois axes (X, Y puis Z), avec des vitesses et accélérations suffisantes pour exciter l'inertie.
- Dans `inertie_vitesses_lineaires`, les vitesses doivent rester faibles hors du déplacement initial. Un mouvement linéaire important pendant les rotations indique que le centre de rotation n'est pas le bon.
- Dans `inertie_brut_vs_filtre`, le signal filtré doit suivre la tendance du signal brut. Le bruit est normal, mais les moments doivent ressortir clairement pendant les oscillations. Si ce n'est pas le cas, refaire la mesure avec une vitesse et une accélération plus élevées.

**2. Vérifier la qualité de l'identification**

- **R² et RMSE** (par axe Mx, My, Mz) : indiquent à quel point le modèle reproduit les moments mesurés. Le critère habituel est un R² supérieur à 0,75 pour chaque axe. Il est possible que le R² soit mauvais pour un axes en particulier car l'inertie généré n'était pas suffisament élevé pour la précision de la loadcell. Dans ce cas, les autres valeurs d'inertie (autre axes de rotation) sont quand même utilisable si le R² est suffisament élevé.
- **Rang et conditionnement** : le rang doit être complet (6/6) et le conditionnement proche de 1. Sinon, les mouvements n'excitent pas assez tous les axes.
- **Avertissement « matrice non définie positive »** : une vraie matrice d'inertie a des moments principaux tous positifs. Si cet avertissement apparaît, les résultats ne sont pas physiquement valides. Vérifier le signe des moments, le retard entre la loadcell et le robot, et la calibration.

**3. Interpréter les résultats**

- **Matrice d'inertie** : elle est exprimée au centre de masse, dans le repère du TCP. Les termes diagonaux sont les moments d'inertie autour de chaque axe et les termes hors diagonale sont les produits d'inertie. Ces derniers sont proches de zéro si l'objet est symétrique par rapport aux axes.
- **Moments et axes principaux** : ils donnent l'inertie dans l'orientation où la matrice est diagonale. Les axes principaux indiquent dans quelle direction l'objet tourne le plus facilement ou le plus difficilement.
- **Mesure vs modèle** : le modèle (pointillés) doit suivre la mesure sur les trois axes. Attention à l'échelle en Y : un axe dont les moments sont très petits peut sembler mal ajusté sans que l'erreur soit importante en valeur absolue. Comparer avec le RMSE.

**Attention** : la mesure n'est valide que si l'objet et sa fixation sont ceux de la calibration. Si l'un des deux change, refaire la calibration avant de mesurer.

### Mesures de tangage, de lacet et de roulis

Cette procédure sert à mesurer les forces et moments aérodynamiques statiques en fonction de l'angle d'attaque α (tangage), de l'angle de dérapage β (lacet) et de l'angle de roulis φ. Le robot positionne le modèle par paliers et la loadcell enregistre les efforts à chaque palier.

#### Conditions de départ

- Le guide de démarrage a été suivi **en entier**.
- L'objet mesuré est celui qui a servi à la calibration. Si l'objet ou sa fixation change, **refaire la calibration**.
- La zone autour du bras est dégagée et l'arrêt d'urgence est à portée de main.
- La vitesse de la soufflerie est stabilisée et notée (elle est requise pour le calcul des coefficients).

#### Étape 1 : vérifier la trajectoire

1. Soufflerie **arrêtée**
2. Configurer les paramètres de la mesure :
   - **Plage d'angle** : angle minimal et angle maximal (ex. de -20° à 20° par défault) ;
   - **Intervalles d'angle entre les paliers** : nombre de paliers entre ces deux angles ;
3. Lancer la mesure désiré en appuyant sur le bon bouton selon la mesure désirée (tangage, lacet ou roulis) et surveiller **toute** la trajectoire. Ni le robot ni le modèle ne doivent entrer en contact avec quoi que ce soit. En cas de risque de contact, appuyer sur l'arrêt d'urgence.

Ne passer à l'étape suivante que si la trajectoire complète s'est déroulée sans problème.

#### Étape 2 : prise de mesure

1. Appuyer sur **Enregistrer CSV**, en bas à gauche de l'écran, puis choisir un dossier et nommer le fichier.
2. Démarrer la soufflerie et attendre que la vitesse soit stable.
3. Lancer la mesure avec les mêmes paramètres qu'à l'étape 1.
4. Surveiller le robot et le modèle pendant toute la mesure.
5. Une fois la mesure terminée, **arrêter l'enregistrement**, puis arrêter la soufflerie.

Répéter les étapes 1 à 2 pour chaque type de mesure (tangage, lacet, roulis).

#### Étape 3 : traitement

1. Ouvrir la page **Processing**.
2. Sélectionner le fichier enregistré avec le bouton <kbd>Parcourir...</kbd> en haut à droite.
3. modifier les paramètres de l'essai (vitesse du vent, masse volumique de l'air, surface, corde et envergure de référence), car ils influencent directement les coefficients. Vérifier qu'ils correspondent à l'essai réalisé.
4. Appuyer sur le bouton <kbd>Analyse aérodynamique</kbd>.
5. Les graphiques sont enregistrés dans le même dossier que le fichier sélectionné.

#### Étape 4 : interprétation des résultats

Les fichiers suivants sont enregistrés dans le même dossier que le CSV traité :

- `*_paliers.csv` : une ligne par palier (angles atteints, vitesse, forces et moments, coefficients et leur écart-type sur le palier) ;
- `*_matrice_aero.csv` : terme constant et pente en α de chaque coefficient (CX, CY, CZ, Cl, Cm, Cn), obtenus par régression linéaire ;
- `*_matrice_aero_incertitude.csv` : incertitude (± 1σ) associée à chacune de ces valeurs ;
- `*_aero_tableau_regression.png` : tableau récapitulatif de la régression, avec le R² de chaque coefficient ;
- `*_aero_longitudinal.png` : figure longitudinale (CL, CD, polaire CL–CD et Cm en fonction de α) ;
- `*_aero_loadcell_brut_vs_filtre.png` : signaux bruts et filtrés (Butterworth) de la loadcell pendant toute la mesure.

**1. Vérifier les signaux de la loadcell**

Commencer par `aero_loadcell_brut_vs_filtre`. Le signal filtré doit suivre la tendance du signal brut sans la déformer. 

**2. Vérifier la qualité de la régression**

Consulter `aero_tableau_regression` (ou `matrice_aero.csv` et `matrice_aero_incertitude.csv`). Le R² indique à quel point une droite représente le coefficient sur toute la plage d'angles. Contrairement à l'analyse d'inertie, il n'y a pas de seuil unique : il faut le lire avec l'ordre de grandeur du coefficient.

**3. Interpréter la figure longitudinale(tangage) ou latérale(lacet)**

La figure générée dépend du type de mesure. Chaque graphique présente un coefficient en fonction de l'angle balayé, avec les points mesurés, une courbe d'ajustement et la pente annotée.

**Figure longitudinale (tangage, en fonction de α)**

- **Portance (CL)** : coefficient de portance, avec sa pente CLα. La pente théorique de la ligne portante est tracée en pointillé pour comparaison.
- **Traînée (CD)** : coefficient de traînée, ajusté par une parabole CD = a·α² + b·α + c. L'angle de traînée minimale est indiqué.
- **Polaire (CL–CD)** : CL en fonction de CD, chaque point correspondant à un angle α. Elle sert à évaluer la finesse du modèle.
- **Moment de tangage (Cm)** : coefficient de moment de tangage, avec sa pente Cmα. Le signe de cette pente indique si le modèle est stable ou instable en tangage.

**Figure latérale (lacet, en fonction de β)**

- Même principe que la figure longitudinale, mais avec les coefficients latéraux (force latérale CY, moment de roulis Cl et moment de lacet Cn) en fonction de l'angle de dérapage β. Leurs pentes indiquent la stabilité latérale du modèle.

**À retenir pour les deux figures**

- Les barres d'erreur représentent l'écart-type des mesures sur chaque palier.
- Les incertitudes indiquées (±) sont celles de la régression (1σ).

**4. Lire les incertitudes**

Les ± des figures et du tableau sont les incertitudes de la régression (1σ). Elles ne comprennent pas l'incertitude propre à la loadcell (hystérésis et non-linéarité de 0,5 % de la plage). Pour comparer deux essais, les différences doivent dépasser ces incertitudes pour être jugées significatives.

---

## Traitement des mesures

Accéder à la page **Processing** afin de filtrer et de traiter les données enregistrées.

1. Sélectionner le fichier de mesures à traiter à l'aide du bouton <kbd>Parcourir...</kbd>.

2. Si vous souhaitez uniquement obtenir un fichier contenant les données filtrées, cliquer sur le bouton <kbd>Mesures Loadcell</kbd>. Le fichier CSV contenant les mesures filtrées sera automatiquement enregistré dans le même dossier que le fichier original.

3. Si vous avez effectué une prise de mesures automatisée d'inertie ou de tangage/lacet, consulter l'étape 3 des sections suivant :
   - [Mesures de tangage, de lacet et de roulis](#mesures-de-tangage-de-lacet-et-de-roulis)
   - [Mesure d'inertie](#mesure-dinertie)

## Mise à jour et désinstallation

**Mise à jour** : télécharger la nouvelle version du `.whl`, puis :

```bash
uv tool install --force ./ur5_plateform-<NOUVELLE_VERSION>-py3-none-any.whl
```

**Désinstallation** :

```bash
uv tool uninstall ur5_plateform
```

---

## Dépannage

| Problème | Piste de solution |
|----------|-------------------|
| `The wheel filename ... is invalid` | Le fichier `.whl` a été renommé ou mal téléchargé. Retélécharger le fichier d'origine sans modifier son nom. |
| `uv` introuvable | Rouvrir le terminal après l'installation. |
| Commande introuvable après installation | `uv tool update-shell`, puis rouvrir le terminal. |
| Le `ping` vers le robot échoue | Vérifier le câble, l'IP de l'ordinateur (`192.168.88.xx`, voir [Configurer l'adresse IP](#1-configurer-ladresse-ip-de-lordinateur)), le port 1 Gbit/s du commutateur et que le robot a fini son initialisation. |
| Impossible de se connecter au robot | Vérifier que le robot est initialisé et en mode de contrôle à distance. |
| Aucune donnée de la loadcell | Vérifier l'alimentation, le câble et le bouton **Login** de la page Loadcell. |
| Inertie mal détectée | Augmenter progressivement la vitesse et l'accélération angulaires (entre 1 et 3 rad/s). |

---

## Développement

Cette section s'adresse aux personnes qui modifient le code. Pour simplement utiliser le programme, voir [Installation du logiciel](#installation-du-logiciel).

### Mise en place

Prérequis : [uv](#1-installer-uv) et git.

```bash
git clone <URL_DU_DÉPÔT>
cd UR5_plateform
uv sync
```

`uv sync` crée l'environnement `.venv` avec Python 3.12 (la version la plus récente prise en charge par `ur_rtde`), les dépendances du programme et les outils de développement (groupe `dev` de `pyproject.toml`). Pour lancer le programme depuis les sources :

```bash
uv run ur5-plateform
```

### Tests

```bash
uv run pytest                  # toute la suite
uv run pytest -k calibration   # seulement les tests dont le nom contient « calibration »
```

Les tests ne demandent aucun matériel : Qt tourne sans fenêtre, et le robot et la loadcell sont simulés (`tests/fakes.py`, `tests/fake_m8128.py`). Ils ne remplacent pas un essai sur la plateforme après une modification des séquences ou de la communication avec le robot ou la loadcell.

Toute correction de bug doit être accompagnée d'un test qui échoue sans la correction.

### Vérifications obligatoires

Avant chaque commit, ces commandes doivent passer sans erreur :

```bash
uv run pytest
uv run ruff check
uv run ruff format --check
uv run pyrefly check
```

`uv run ruff format` reformate les fichiers et `uv run ruff check --fix` corrige ce qui peut l'être automatiquement. La configuration des outils est dans `pyproject.toml`, et leurs versions y sont fixées pour que tout le monde obtienne les mêmes résultats. Le dossier `Old version/` (anciennes versions archivées) n'est pas maintenu et est exclu des vérifications.

### Conventions

- **Annotations de types** : chaque fonction a un type de retour et chaque argument un type (ruff le vérifie ; les arguments des tests et des fixtures pytest en sont dispensés). Les attributs d'instance sont déclarés dans le corps de la classe, sans valeur, puis assignés dans `__init__` :

  ```python
  class LoadcellWorker(QThread):
      host: str
      latest: WrenchState | None

      def __init__(self, host: str) -> None:
          super().__init__()
          self.host = host
          self.latest = None
  ```

- **`# pyrefly: ignore`** seulement pour un bug avéré des stubs d'une bibliothèque, avec un commentaire qui l'explique. Utiliser `Signal(...)` (`qt_signal.py`) au lieu de `pyqtSignal(...)`, pour la même raison.
- **Langue** : commentaires, messages et noms en français, comme le reste du code.

### Threads

L'architecture est décrite dans [`docs/design/threading-refactor.md`](docs/design/threading-refactor.md), à lire avant de toucher aux threads, aux séquences ou à l'affichage. Les règles principales :

- le thread de l'interface ne doit jamais bloquer : les échanges avec le robot, la loadcell et les fichiers se font dans d'autres threads ;
- l'interface de commande RTDE n'est pas thread-safe : chaque appel se fait sous le verrou `rtde_lock`, sans jamais attendre en le gardant ;
- les données à haute fréquence (robot, loadcell) ne passent pas par un signal Qt par échantillon : chaque thread publie son dernier état, que les autres lisent à leur rythme ;
- le graphe en direct coûte cher à redessiner : mesurer son coût avant et après toute modification de l'affichage.

---
## Auteur

David Ferron, stagiaire en génie robotique, 3IT, Université de Sherbrooke.

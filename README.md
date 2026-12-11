# Mini ascenseur à trois étages — Phases 3 à 7

ENET'COM · Génie Industriel et Informatique (1GII) · 2026–2027
Aymen Awedni · Tawfik Bouzgenda · Khalil Hammouda · Encadrantes : Dr.-Ing. F. Masmoudi, Dr. M. Bouri

Modélisation, simulation (Python, MATLAB, Simulink), conception virtuelle (FreeCAD, schéma électrique, BOM) d'un mini ascenseur à trois étages
(moteur à courant continu + réducteur + tambour + cabine).

Modèle : `Y(s)/U(s) = Kv / ( s (τ s + 1) )`, avec une perturbation `d` (poids de la cabine, charge ajoutée).
Commande retenue : PI (`Kp = 150 V/m`, `Ti = 2 s`) avec saturation ±12 V et anti-windup.

> Les valeurs numériques (moteur, réducteur, masse, prix) sont des **estimations**, à remplacer par les valeurs réelles de la maquette.

## Contenu du dépôt

| Dossier / fichier | Rôle |
|---|---|
| `simulation/simulation_ascenseur.py` | Simulation Python (Euler) : boucle ouverte, P, PI, anti-windup, trajet N1→N3→N2→N1 |
| `simulation/simulation_ascenseur.m` | Même simulation en MATLAB, sans Simulink |
| `simulink/courbes_simulink.m` | Construit un modèle Simulink et trace les courbes des phases 3–4 |
| `simulink/phase5_essais_simulink.m` | Essais E1 à E5, trois réglages de gains, essai original ; écrit `resultats_phase5.csv` et `figures_phase5/` |
| `simulink/*.slx` | Modèles Simulink (modèle construit à la main et modèle généré) |
| `cao/ascenseur_freecad.FCMacro` | Script FreeCAD : vue assemblée (`EXPLODE = 0`) et vue éclatée (`EXPLODE = 1`) |
| `cao/*.FCStd` | Fichiers FreeCAD générés |
| `electrique/schema_electrique_ascenseur.drawio` | Schéma électrique modifiable (diagrams.net) |
| `gestion/BOM_et_Gantt_ascenseur.xlsx` | Nomenclature (BOM) et diagramme de Gantt |
| `rapport/` | Sources LaTeX du rapport final (`main.tex`, `phases_5_7.tex`, `references.bib`) |
| `resultats/` | `resultats_phase5.csv`, `resultats_reference_python.json`, figures |

## Exécution

**Python** (Python 3, `numpy`, `matplotlib`) :
```
python3 simulation/simulation_ascenseur.py
```
Crée `figures/` et `metrics.json`.

**MATLAB** (R2018b ou plus récent) : ouvrir `simulation/simulation_ascenseur.m` et cliquer sur **Run**. Les figures sont dans `figures_matlab/`.

**Simulink** (MATLAB avec Simulink, ou MATLAB Online) :
1. Ouvrir `simulink/phase5_essais_simulink.m` et cliquer sur **Run** (une trentaine de simulations).
2. Le script construit le modèle `ascenseur_phase5.slx`, lance les essais et écrit `resultats_phase5.csv` ainsi que les figures dans `figures_phase5/`.

**FreeCAD** : menu *Macro → Macros…*, ouvrir `ascenseur_freecad.FCMacro`, exécuter ; mettre `EXPLODE = 1` puis ré-exécuter pour la vue éclatée. Les fichiers `.FCStd` sont enregistrés dans le dossier personnel.

## Paramètres (modifiables en début de chaque script)

| Paramètre | Valeur estimée |
|---|---|
| Résistance d'induit `R` | 4 Ω |
| Constante de couple `Kt` | 0,03 N·m/A |
| Inertie ramenée au moteur `Jm` | 2·10⁻⁵ kg·m² |
| Frottement visqueux `b` | 2·10⁻⁵ N·m·s/rad |
| Rapport de réduction `N` | 30 |
| Rayon du tambour `r` | 2 cm |
| Masse de la cabine `m` | 0,5 kg |
| Rendement `eta` | 0,6 |
| Tension maximale `Umax` | 12 V |
| Distance entre étages `h` | 20 cm |

## Résultats de référence (modèle Python, mêmes paramètres)

| Essai | Résultat |
|---|---|
| Commande P (`Kp = 150`), perturbation | erreur finale 6,8 mm |
| Commande PI (`Kp = 150`, `Ti = 2 s`), perturbation | erreur finale 0,05 mm, dépassement 2 % |
| Anti-windup, N1→N3 | dépassement 1 % (38 % sans anti-windup) |
| Variation de `Kv` et `τ` de ±20 % | stable, dépassement < 3 % |
| Quantification du codeur | erreur finale ≈ q/2 |

Les valeurs détaillées sont dans `resultats/resultats_reference_python.json`. Les courbes Simulink peuvent différer légèrement (solveur ode45 contre Euler).

## Historique

- Phases 1–2 : étude préliminaire et état de l'art.
- Phases 3–4 : modélisation, simulation Python et MATLAB, commandes P et PI.
- Phase 5 : modèle Simulink, essais E1 à E5, trois réglages de gains, essai original.
- Phase 6 : modèle FreeCAD, schéma électrique, BOM.
- Phase 7 : rapport Overleaf, bibliographie Zotero, README, Gantt, présentation.

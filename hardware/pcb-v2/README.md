# Carte de contrôle Mini-Sumo — PCB v2

Carte dédiée qui remplace le prototype sur carte de développement ESP32.
Conçue dans **Altium Designer**, fabriquée et assemblée (deux faces) par **JLCPCB** en décembre 2026.

| Face supérieure | Face inférieure |
|---|---|
| ![Top](images/pcb_v2_top_3d.jpg) | ![Bottom](images/pcb_v2_bottom_3d.jpg) |

---

## Caractéristiques

| Élément | Choix |
|---|---|
| Format | 81,9 × 97,9 mm, forme en « T » adaptée au châssis |
| Empilage | 4 couches : Top / Int1 (GND) / Int2 / Bottom, 1,6 mm, cuivre 1 oz |
| Finition | ENIG |
| Assemblage | CMS sur les deux faces (JLCPCB Standard PCBA) |
| Règles | Piste/espacement min. 0,125 / 0,12 mm ; nets moteur 0,3 mm min., 0,2 mm d'isolement |

## Blocs fonctionnels

| Bloc | Composants |
|---|---|
| MCU | ESP32-S3-WROOM-1-N4 (antenne en bord de carte, zone keep-out) |
| USB | USB-C JAE DX07S016JA1R1500, protection ESD USBLC6-2SC6, CC 5,1 kΩ |
| Puissance | LiPo 2S (7,4 V) via connecteur Molex KK, connecteur de charge en parallèle, commutation par P-MOSFET (DMG2305UX) avec Zener de protection |
| Régulation | Module abaisseur MPS MPM3530 (3,3 V) |
| Moteurs | 2 × TI DRV8213 (pont en H, mesure de courant IPROPI) |
| IMU | ST LSM6DSV16X en SPI |
| Capteurs ToF | 6 × VL53L0X sur connecteurs JST SH 4 broches, via multiplexeur I2C TCA9548A |
| Encodeurs | 2 connecteurs 6 broches (M+, 3V3, A, B, GND, M-) |
| IHM | 3 boutons poussoirs, LED, buzzer piloté par transistor |
| Debug | UART0 (RX/TX/GND) sur pastilles de test |

## Fichiers de fabrication

Dossier [`fabrication/`](fabrication) :

- `robot_sumo_gerber.zip` : Gerber RS-274X + perçage NC (trous métallisés / non métallisés séparés)
- `robot_sumo_BOM_JLCPCB.csv` : nomenclature avec références LCSC
- `robot_sumo_CPL_JLCPCB.csv` : fichier de placement, rotations corrigées pour les modèles JLCPCB

## Ce que la mise en fabrication m'a appris

1. **Vérifier la numérotation des empreintes, pas seulement le schéma.** L'empreinte du TCA9548A dans le PCB avait ses pastilles numérotées en miroir (sens horaire vu de dessus). Le DRC ne voit rien : les nets sont cohérents avec le schéma. Détecté en comparant l'ordre des pastilles à la fiche technique, corrigé avec *Update From PCB Libraries* puis reroutage.
2. **Les rotations Altium ≠ rotations JLCPCB.** SOT-23, QFN et LGA demandaient 90° ou 180° de correction. Chaque composant polarisé a été vérifié dans l'aperçu JLCPCB (broche 1 du modèle sur la broche 1 de l'empreinte).
3. **Garder les pistes hors de la zone d'antenne** de l'ESP32-S3 et vérifier le keep-out sur toutes les couches.
4. **Ne jamais supprimer GND/VDD33 en bloc** lors d'un reroutage : les vias vers les plans internes disparaissent avec.

## Statut

- [x] Schéma et routage, DRC sans erreur électrique
- [x] Commande JLCPCB passée (5 PCB, 2 assemblés)
- [ ] Réception et tests de mise sous tension
- [ ] Portage du firmware ESP32 → ESP32-S3

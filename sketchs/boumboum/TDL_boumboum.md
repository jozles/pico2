# TDL boumboum

État au Dec 7, 2026. Référence : « groupe, numéro ». Ce qui est fait n’y reste pas ; renuméroter quand un item est retiré (directive 22).

## 1. LFM / chaîne de contrôle

1. Risque de boucle sans fin dans update\_inputs : une entrée dont la modification change la sortie de son objet rappelle update\_inputs (cas du LFM notamment). Limité à 4 niveaux pour le LFM (lfmDepth dans setLfm) ; cas général non traité.
2. Configuration par entrée du LFM : nombre de pas du coder de niveau, selon ce que l’entrée pilote (64 pour un volume, plus pour une fréquence).

## 2. ADSR

1. Possibilité de suspendre puis de reprendre les ADSR.
2. Nouvelles formes pour les ADSR (faites : rc à creux, demi-sinus 180° à creux, marches, voir ctl\_values.h § 3.e) : position du creux, sinus 90° rapide-lent et lent-rapide, rebond (à régler à l’oreille), palier plat ; l’arc à 2 réglages pourrait remplacer les premières formes, après écoute ; entrées et atténuateurs de la forme et du creux, atténuateur du sustain (coders de la version PCB).

## 3. LFO

1. Contrôle de mode par LFO, avec : a. un coder de choix du mode ; b. un coder de déclenchement ; c. une entrée de déclenchement, combinée en « ou » avec ce coder ; d. les modes : 0 = free run, 1 = de 0 au maximum puis stop, 2 = de 0 à 0 puis stop, 3 = une période puis stop, 4 = stop forcé.
2. Sortie unipolaire pour chaque onde : uni = (bi + 0x7fff) >> 1, à compléter dans lfos\_outputs\_names.def.

## 4. fillVoiceBuffer\_mono / oscillateurs

1. Prendre en compte le rapport cyclique (rc) sur sqr, ce qui demande de réécrire sqr. À vérifier aussi dans lfosHandler.
2. Regrouper sin+tri et saw+sqr avec un vsBuffer élargi à 64 bits. Le gain est à mesurer.
3. Sauter les calculs quand une amplitude vaut 0 (le bruit notamment).

## 5. Filtre

1. Terminer le branchement de filterProcess dans fillVoiceBuffer\_mono et mesurer le coût réel par voice. (Peut-être déjà fait : à vérifier avant de le retirer.)
2. Choix configurable entre 12 dB et 24 dB (2 ou 4 étages).
3. Résonance, rebouclage global et auto-oscillation.
4. Option « pas de filtrage » (bypass), reportée. Une garde `if(stages==0) return x;` est nécessaire dans tous les cas. Sans elle, avec stages = 0, la boucle do/while fait déborder le compteur et lit hors de z\[\].
5. Lissage de la coupure : la constante de temps est fixée à 160 ms.
6. Voice 1 d’OLD\_TEST : elle disparaît sur toutes les notes basses (déjà en 1.5b) et gagne environ 3 dB sur les notes hautes. Pistes : précision du filtre à coupure basse et faible niveau, et résonance (150) avec une coupure qui suit la note. À voir après les ADSR.

## 6. Pistes de performance

1. Relever les résultats du chronométrage PROF, d’abord sinus seul puis tout allumé. Mesures déjà faites par voice, filtre actif : sinus seul 262 µs, + bruit 312 µs, + dent de scie 318 µs, tout 370 µs. Le budget est de 410 µs.
2. Fusionner les deux boucles des sections du filtre.
3. Accumuler le mixage en mono et recopier une seule fois en stéréo à la fin. Aujourd’hui, vb\[0\] et vb\[1\] sont écrits à chaque échantillon.
4. Ajouter le sinus au masque des boucles, ou le sauter quand son amplitude vaut 0.
5. Passer SAW\_FROM\_TABLE à 0 quand le message « gap N » de démarrage affiche N = 0 ou 1, puis chronométrer.
6. Retirer clickCheck, PROF, envLogPush et envLogDump une fois les mesures finies.
7. Interruption à 1 kHz : 16,6 µs par ms en moyenne, 24 µs au plus (2026-12-17, après glissement sur les seuls niveaux qui bougent et étalement des LFO), soit environ 190 µs par tampon ; le balayage des coders (8,3 µs) est le premier poste (voir 6,8) ; mesure par handler : TEST\_IRQ\_PROF.
8. Coders : balayage par PIO et DMA (CLR, CLK et lecture des 2 CPLD en cascade, 36 coders, version PCB), décodage des seules positions changées.

## 7. Architecture générale

1. Réverbération et écho par voice, en bus partagé après le filtre.
2. Nombre de voices alloué dynamiquement.
3. Passer lfoScopeBufReal (49 Ko) en int16\_t et adapter le mode 2 de scope().
4. Réviser tft\_frame (153 Ko) : le couper en 2 bandes ? Il disparaîtra avec l’afficheur ESP32.
5. Chaîne i2s → MAX98357A avec le coder de volume à 30 : on entend de la distorsion alors que le scope montre environ −9 dBFS.
6. genAmpl n’est pas traité à plusieurs endroits.
7. Déplacer ctlCombine dans un futur fichier dynamic\_tools (nom à rediscuter).
8. Module de conformation des entrées (lois lin/log/exp), avec un coder dédié. Reste à décider le traitement des entrées bipolaires. Pour le LFM, c’est réglé par sa 2e sortie, la sortie de niveau LMUXL (le gain multiplie les amplitudes) : voir ctl\_values.h § 3.d.
9. Cibles : 24 voices en 10,5 ms par tampon ; au moins 16 ADSR, 16 LFO, 16 LFM, probablement 8 séquenceurs, 2 échos, 2 réverbs, gestion d’un clavier polyphonique à 8 voix ; le contrôle en moins de 500 µs par tampon ; 36 coders (version PCB, 2 CPLD en cascade). Le second cœur reste en réserve pour de futurs développements.
10. TEST\_REVERB ne compile pas : REVB\_TEST\_LOG\_LEN est commenté dans const.h et vsetup est appelé avec 19 arguments (tests.cpp, vers la ligne 694). À réparer avec le travail sur la réverbération.

## 8. MIDI

1. Entrée MIDI sur l’UART1, réception sur GP9. Sortie éventuelle sur GP8. L’UART0 reste réservé à l’ESP.

## 9. Menus

1. MAPPING\_2 : ajouter le réglage des entrées (décalage, mode de déclenchement, seuil).
2. Regrouper les menus écho et réverbération.
3. Quand une entrée est déconnectée : garder la dernière valeur reçue (fonctionnement actuel) ou revenir à la valeur du coder ? Piste : une option par entrée, avec `update_inputs(entrée, 0)` après disconnect\_input.

## 10. Objets à créer

1. Sample & hold (échantillonneur-bloqueur).

## 11. Séquenceur

1. Pour un canal qui pilote des fréquences, le gain multiplicatif fausse les intervalles. On laisse donc l’atténuateur « à fond ». À discuter à l’usage.
2. Configuration par canal : nombre de pas des coders de niveau, selon ce que le canal pilote (64 pour un volume, plus pour une fréquence).

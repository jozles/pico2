#ifndef _CONTROLES_EFFETS_H_
#define _CONTROLES_EFFETS_H_

/* ==========================================================================================================
   controles_effets.h : documentation seule (aucun code)
   1. philosophie des signaux de contrôle
   2. réglages des effets : écho et réverb
   ========================================================================================================== */

/* ==========================================================================================================
   1. PHILOSOPHIE DES SIGNAUX DE CONTRÔLE

   1.1 Les objets
       Les objets de l'application sont des boîtes munies d'entrées et de sorties :
       voices, LFO, ADSR, touch buttons, LFM (mélangeurs de contrôles), écho, réverb.
       Le nombre maxi d'entrées et de sorties est fixe pour tous les objets d'un même type.
       Les variables sont réparties en trois jeux de tables :
       1. les objets (tables indicées par le numéro d'objet) ;
       2. les entrées de contrôle (tables indicées par le numéro d'entrée) ;
       3. les sorties de contrôle (tables indicées par le numéro de sortie).
       Le « câblage » d'une entrée sur une sortie se fait dans ces tables (connect_input, disconnect_input).

   1.2 Les sorties de contrôle
       1. toutes les sorties de contrôle sont des int16_t signés (LFO, ADSR, LFM, touch buttons...) ;
       2. les ADSR ne donnent que des valeurs positives, les touch buttons 0 ou 1 ;
       3. prévu (TDL) : pour chaque sortie de LFO et de LFM, une seconde sortie de 0 à 32 767.

   1.3 Les entrées de contrôle
       Chaque entrée réglable a deux coders :
       1. le coder de base : la valeur manuelle ;
       2. le coder d'atténuation (0 à 255) : la part de la valeur externe (sortie d'objet branchée) qui s'ajoute.
       Certains paramètres n'ont pas d'entrée externe et n'ont donc qu'un coder.

       Plages des coders de base :
       1. niveaux de son : 0 à 63, table logarithmique waveLevel[64] (0 = coupé) ;
       2. gain de voice et niveau d'ADSR : amplLevel[32], pas de 3 dB ;
       3. durées : 0 à 127 (DUR_ECH_NB), table de 2 ms à 13 s ;
       4. fréquences : 409 pas par octave, 11 octaves, table ;
       5. rapport cyclique (rc) : 0 à 64, centre 32 (33 tables).

   1.4 Combinaison d'un coder et d'une entrée
       1. cas général (« banalisé », la norme) : ctlCombine (frequences.cpp)
              valeur = coder + ((entrée >> décalage) * atténuateur) >> MAX_CTL_ATT_SHIFT, bornée à [lo, hi]
          le décalage recadre l'entrée int16_t sur la plage de l'entrée concernée
          (fréquence sur 13 bits, durée sur 7 bits, rc sur 5 bits...) ;
       2. fréquences et durées : l'addition se fait en linéaire (sur les crans), la conversion par table vient après ;
          la valeur convertie est un pas de lecture de table, lu par le gestionnaire de l'objet
          (fillVoiceBuffer, lfosHandler, adsrHandler...) à sa propre fréquence d'échantillonnage ;
       3. niveaux de son (envois et retours des effets, niveaux des ondes) : le coder est d'abord converti par
          sa table, puis l'entrée atténuée est ajoutée (echoLevel : waveLevel[coder] + entrée atténuée,
          borné à 0..32 767).

   1.5 Mise à jour et propagation
       1. setAAAAxxxxCoders(...) : charge les coders de l'objet AAAA pour l'entrée xxxx, puis appelle setAAAAxxxx ;
       2. setAAAAxxxx(...) : recalcule les variables internes à partir des coders et des valeurs d'entrée mémorisées,
          met à jour les sorties, et propage les sorties modifiées par update_inputs ;
       3. update_inputs(id, valeur) : met à jour toutes les entrées branchées sur la sortie id (chaîne des id) ;
       4. la fonction set est utilisée à trois endroits : les initialisations, la saisie des coders (menus)
          et update_inputs ;
       5. les fonctions set coupent les interruptions pendant le chargement et le calcul : l'interruption qui met
          à jour les entrées calcule les mêmes valeurs, il ne faut pas d'entrelacement ;
       6. les paramètres utilisés par la production du son sont ainsi tenus à jour en continu, et relevés
          au début du remplissage de chaque buffer.

   1.6 Points ouverts (voir la TDL)
       1. risque de boucle sans fin dans update_inputs (une entrée dont la modification change la sortie de son
          propre objet, cas du LFM) ;
       2. ctlCombine devra passer dans un futur fichier dynamic_tools ;
       3. le paramètre de « normalisation » associé à chaque entrée n'est pas utilisé partout.
   ========================================================================================================== */

/* ==========================================================================================================
   2. RÉGLAGES DES EFFETS

   2.1 Écho : setEchoCoder(echo, coderDur, coderDurA, coderInj, coderInjA, coderRet, coderRetA)
       1. echo : numéro de l'écho (MAX_ECHO = 1) ;
       2. coderDur : retard entre le son et sa répétition, cran 0 à 127, plus de crans pour les retards courts :
              cran 0 : 20 ms ; 60 : 70 ms ; 70 : 104 ms ; 80 : 156 ms ; 90 : 235 ms ;
              100 : 352 ms ; 110 : 523 ms ; 120 : 768 ms ; 127 : 1 s ;
          un changement de retard se fait par un fondu de 46 ms entre l'ancien et le nouveau ;
       3. coderInj : réinjection (part de la sortie renvoyée à l'entrée, qui fait les répétitions suivantes),
          cran 0 à 63, proportionnelle, de 0 (une seule répétition) à 0,9 au cran 63 ;
          baisse de chaque répétition par rapport à la précédente :
              cran 20 : environ 11 dB ; cran 32 : environ 7 dB ; cran 40 : environ 5 dB ; cran 63 : environ 1 dB ;
       4. coderRet : niveau de retour (volume de l'écho dans la sortie), cran 0 à 63, table waveLevel ;
       5. coderDurA, coderInjA, coderRetA : atténuateurs (0 à 255) des entrées externes ECHD, ECHI, ECHR ;
          à 0, seul le coder compte.

       Envoi d'une voice : setVoiceEchoCoders(v, coder, coderAtt)
       1. coder : niveau envoyé vers l'écho, cran 0 à 63, table waveLevel (0 = pas d'envoi) ;
       2. coderAtt : atténuateur (0 à 255) de l'entrée externe d'envoi VECH ;
       3. une voice muette (gain à 0) ne réveille pas l'écho ;
       4. l'écho s'arrête seul quand sa sortie est restée sous ECHO_SILENCE pendant tout un retard,
          et sa ligne est alors vidée par DMA.

       Écho franc : retard 90 à 110, réinjection 0 à 40, retour et envoi 55 à 63, atténuateurs à 0,
       et surtout un son source plus court que le retard (attaque et relâchement courts),
       sinon les répétitions se chevauchent et se fondent comme une réverb.

   2.2 Réverb : setRevbCoder(rev, coderDur, coderDurA, coderShi, coderShiA, coderRet, coderRetA)
       1. rev : numéro de la réverb (MAX_REV = 1) ;
       2. coderDur : durée de la réverb, cran 0 à 127 (environ 0,3 s au cran 0 à 5 s au cran 127,
          mesuré sur PC pour la version grande salle) ;
       3. coderShi : brillance, cran 0 à REVB_SHI_STEPS - 1 ; cran du haut = pas d'amortissement des aigus ;
       4. coderRet : niveau de retour, cran 0 à 63, table waveLevel ;
       5. coderDurA, coderShiA, coderRetA : atténuateurs (0 à 255) des entrées externes REVD, REVS, REVR.

       Envoi d'une voice : setVoiceRevbCoders(v, coder, coderAtt)
       1. coder : niveau envoyé vers la réverb, cran 0 à 63, table waveLevel (0 = pas d'envoi) ;
       2. coderAtt : atténuateur (0 à 255) de l'entrée externe d'envoi VREV.
   ========================================================================================================== */

#endif // _CONTROLES_EFFETS_H_

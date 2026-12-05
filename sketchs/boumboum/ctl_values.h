#ifndef _CTL_VALUES_H_
#define _CTL_VALUES_H_

/* =====================================================================================================
   Les valeurs de commande : coders, entrées, sorties de contrôle, et leur traitement
   (fichier d'explications seulement : aucun code, il n'est inclus nulle part ; voir aussi fillvoices.h
   pour la production du son)

   Fichiers : input_tables_management.cpp (tables des entrées et sorties, update_inputs),
              frequences.cpp (ctlCombine, voices, LFO, filtre), miscControls.cpp (ADSR, LFM, écho,
              réverbération, touch buttons), sound_level_management.cpp (niveaux), sequencer.cpp,
              menus.cpp et boumboum.cpp (saisie par les coders), util.cpp (interruption à 1 kHz)
   ===================================================================================================== */


/* -----------------------------------------------------------------------------------------------------
   1. Les signaux de contrôle
   -----------------------------------------------------------------------------------------------------
   1.a Toute sortie de contrôle est un int16_t ; c'est l'entrée qui le reçoit qui l'interprète :
       - bipolaire : −0x7fff..0x7fff (ondes des LFO) ;
       - unipolaire : 0..0x7fff (forme de l'ADSR, niveaux) ;
       - gate : 0 ou 0x7fff (ADSR_GATE, touch buttons ; plus tard les gates du séquenceur).

   1.b Une sortie arrive brute à l'entrée (update_inputs, § 5) : le recadrage (décalage) et
       l'atténuation sont faits par la fonction setxxxxyyyy de l'objet qui reçoit (§ 3 et § 4).

   1.c Déclenchement (gates) : sur le passage du seuil ctl_input_tlev[] (1 par défaut), dans le sens
       donné par ctl_input_trig[] (§ 6).


   -----------------------------------------------------------------------------------------------------
   2. Les coders
   -----------------------------------------------------------------------------------------------------
   2.a Coder de base standard : 0..MAX_CODER_VAL (255), utilisé décalé de CODER_BASE_SHIFT (7) :
       255 donne 0x7f80, la même échelle 16 bits que l'entrée atténuée. Utilisé par le LFM, le niveau
       et les pas des séquenceurs, le niveau général du synthé.

   2.b Coder d'atténuation : 0..MAX_ATT_CODER_VAL (256) ; il multiplie la valeur de l'entrée, puis le
       produit est décalé de MAX_ATT_CODER_SHIFT (8) : à 256 l'entrée passe entière, à 0 elle est coupée.

   2.c Coders particuliers (valeur maxi, conversion) :
       - fréquence d'une voice : 0..8447, 11 octaves de 768 pas (64 pas par demi-ton) ; calcFreq ;
       - fréquence d'un LFO : 0..9983, 13 octaves de 768 pas, 13 octaves sous les voices (÷ 8192) ;
       - coupure du filtre : 0..7680, 10 octaves de 768 pas ; table filterGTab ;
       - rapport cyclique : 0..MAXCODER_RC, le milieu (MAXCODER_RC / 2) = symétrique ;
       - durées (ADSR, écho, réverbération) : 0..127 (DUR_ECH_NB − 1), courbe yTableQ16 ;
       - niveau d'une onde : 0..63, table waveLevel (69 dB en 62 pas, 0 = coupé) ;
       - gain d'une voice, niveau de sustain de l'ADSR : 0..31, table amplLevel (pas de 3 dB) ;
       - envois et retours de l'écho et de la réverbération : 0..63, table echoLevelTab (30 dB) ;
       - réinjection de l'écho, brillance de la réverbération : 0..63 ;
       - résonance du filtre : 0..255.

   2.d Accélération (coder.cpp) : selon le temps depuis le cran précédent, un cran vaut 1, 4, 16 ou 64.
       Gros pas : tant que le touch button CODER_COARSE_TOUCH est touché, un cran d'un coder de fréquence
       (maxi ≥ 1024) vaut un demi-ton (64), sans accélération.

   2.e Le maxi de chaque coder est donné, menu par menu, par les tables menuMaxXxxCoders de boumboum.cpp
       (CODER_NB éléments) ; un maxi à 0 bloque le coder à 0.


   -----------------------------------------------------------------------------------------------------
   3. Le calcul d'une entrée : ctlCombine (frequences.cpp)
   -----------------------------------------------------------------------------------------------------
   3.a valeur = coder + ((entrée >> décalage) × atténuateur) >> MAX_ATT_CODER_SHIFT,
       bornée à [mini, maxi]. Seul le résultat final est borné, jamais les calculs intermédiaires.

   3.b Décalage d'entrée d'une grandeur en pas : 15 − log2(nombre de pas). Une entrée à pleine échelle,
       atténuateur à fond, parcourt alors toute la plage de la grandeur. Valeurs utilisées :
       - fréquences (voices, LFO, filtre) : 3, soit 6144 unités par octave sur un signal : un signal à
         pleine échelle couvre ±5,3 octaves ;
       - rapport cyclique : 9 (un tour complet des 64 tables) ;
       - durées (ADSR, écho, réverbération) : 8 (128 pas) ;
       - réinjection de l'écho, brillance de la réverbération : 9 (64 pas) ;
       - niveau de sustain de l'ADSR : 10 (32 pas) ;
       - résonance du filtre : 7 ;
       - amplitudes (ondes, gain, envois, retours) : 0 : le coder est d'abord converti par sa table de
         niveaux, puis l'entrée atténuée s'y ajoute en linéaire ;
       - coders de base standard (LFM, séquenceurs, niveau général) : coder << CODER_BASE_SHIFT +
         (entrée × atténuateur) >> MAX_ATT_CODER_SHIFT, sans décalage de l'entrée.

   3.c La « normalisation » par entrée est abandonnée (ctl_input_norm reste en commentaire, exprès).
       Un module commun de lois (lin, log, exp...) est prévu pour plus tard (TDL).


   -----------------------------------------------------------------------------------------------------
   4. Deux fonctions par paramètre : setXxxCoders et setXxx
   -----------------------------------------------------------------------------------------------------
   4.a setXxxCoders(objet, coders...) range les coders dans les variables de l'objet, puis appelle setXxx.
       Elle est appelée par les inits et par les menus (menuLineDsp).

   4.b setXxx(objet) calcule seulement, à partir des coders rangés et de la valeur rangée de l'entrée
       (ctl_input_val). Elle est appelée par setXxxCoders et par update_inputs quand l'entrée change.
       Si une sortie de l'objet change (LFM par exemple), elle appelle update_inputs à son tour.

   4.c setXxxCoders masque les interruptions pendant le rangement et le calcul : update_inputs tourne
       dans l'interruption à 1 kHz et appelle le même setXxx ; sans masquage, un calcul pourrait être
       interrompu entre le rangement du coder et celui de l'atténuateur, et utiliser l'un neuf et
       l'autre ancien.

   4.d Exemples : setVoiceFreqCoders / setVoiceFrequency, setVoiceFilter / setVoiceFilterFrequency,
       setVoiceAmplCoders / setVoiceAmpl, setAdsrDurCoders / setAdsrDur, setLfmCoders / setLfm,
       setEchoCoder / setEcho, setSeqCoders / setSeqGain, setSynthLevelCoders / setSynthLevel.

   4.e Les valeurs calculées sont lues par les producteurs : fillVoices une fois par tampon (11,6 ms),
       les handlers de l'interruption à 1 kHz à leur propre cadence (§ 7).


   -----------------------------------------------------------------------------------------------------
   5. La chaîne des entrées et des sorties (input_tables_management.cpp)
   -----------------------------------------------------------------------------------------------------
   5.a Chaque entrée de chaque objet a un identifiant unique, indice des tables ctl_input_xxx[] :
       valeur, valeur précédente, source, mode et seuil de déclenchement, type de mise à jour, numéro
       d'objet, nom. Les tables xxx_ctl_input_id[objet][entrée] donnent ces identifiants (lfm, écho,
       réverbération : [entrée][objet]). L'identifiant 0 n'est utilisé par aucune entrée.

   5.b De même chaque sortie a un identifiant, indice de ctl_output_name[] et ctl_output_id_chain[] ;
       tables xxx_ctl_output_id[objet][sortie] (lfm : [sortie][objet]). La sortie 0 est la sortie nulle.

   5.c Connexion : ctl_output_id_chain[sortie] donne la première entrée connectée (NO_LINK s'il n'y en a
       pas), ctl_input_id_chain[entrée] la suivante, et ctl_input_srce[entrée] la sortie connectée.
       connect_input ajoute une entrée en fin de chaîne, disconnect_input la retire (sous le spin lock
       CTL_INPUTS_LOCK). Le menu mapping fait ces connexions, et règle le décalage, le mode et le seuil
       de déclenchement de chaque entrée.

   5.d update_inputs(première entrée, valeur) parcourt la chaîne : pour chaque entrée elle range la
       valeur dans ctl_input_val, puis ctl_input_update_type (Update_types, update_types.def) choisit le calcul (VCE_FREQ →
       setVoiceFrequency, SEQ_LEV → setSeqGain, A_START → déclenchement de l'ADSR, etc.), avec le
       numéro d'objet ctl_input_object.

   5.e Risque de boucle : une sortie qui revient, directement ou non, sur une entrée de son propre objet
       relance update_inputs sans fin. setLfm limite cette récursion à 4 niveaux (lfmDepth) ; le cas
       général n'est pas traité (TDL).


   -----------------------------------------------------------------------------------------------------
   6. Les déclenchements
   -----------------------------------------------------------------------------------------------------
   6.a Modes (Inputs_trig_modes, ctl_input_trig) : aucun, montée (valeur ≥ seuil alors que la précédente
       était < seuil), descente (valeur ≤ seuil alors que la précédente était > seuil), les deux.

   6.b La valeur précédente est gardée dans ctl_input_prev_val.

   6.c Utilisé pour l'instant par l'entrée start de l'ADSR (montée, seuil ADSR_START_TLEV = 1 : une
       gate de 0 à 0x7fff, ou un LFO qui passe du négatif au positif, déclenche) ; prévu pour le
       start/stop et l'horloge des séquenceurs.


   -----------------------------------------------------------------------------------------------------
   7. Les cadences (interruption à 1 kHz, pwm_irq_handler, util.cpp)
   -----------------------------------------------------------------------------------------------------
   7.a Chaque ms : compteur millisCounter, lecture des coders, de leurs switchs et des touch buttons
       (coderTimerHandler), glissement des niveaux des coders (ampGlideTick), glissement de la coupure du
       filtre (filterGlideTick), LED WS2812.

   7.b Toutes les 10 ms : LFO (lfosHandler) ; toutes les 2 ms : ADSR (adsrHandler). Leurs sorties
       passent par update_inputs : toute la chaîne des entrées tourne donc dans l'interruption.

   7.c Glissements : un cran de coder de niveau ne fait pas de saut (2 passe-bas de 16 ms en cascade,
       environ 50 ms de 10 % à 90 %) ; le code de coupure du filtre glisse avec une constante de 160 ms.
       La modulation (entrées) s'ajoute après le glissement et reste rapide. Pas de glissement pendant
       les 1,5 premières secondes.


   -----------------------------------------------------------------------------------------------------
   8. La saisie dans les menus (menus.cpp, boumboum.cpp)
   -----------------------------------------------------------------------------------------------------
   8.a Chaque menu a 3 tables de CODER_NB éléments : menuXxxCoders (valeur courante de chaque coder,
       mise à jour par l'interruption), menuMaxXxxCoders (maxima), xxxVar (pointeurs). xxxVar[k] sert le
       coder k + 1 et pointe sur le tableau des valeurs de ce coder pour chaque ligne du menu :
       xxxVar[k][ligne]. Un pointeur nullptr : coder inutilisé dans ce menu. Le coder 0 choisit la ligne.

   8.b coders_for_menu scrute tous les coders ; quand la valeur d'un coder diffère de xxxVar[k][ligne],
       elle la range puis appelle menuLineDsp(..., VAR_CHANGE), qui appelle la bonne fonction
       setXxxCoders selon le type de menu et le numéro du coder, puis réaffiche la ligne.

   8.c Niveau général du synthé : GLCODER (14) et GLCODERATT (13) sont actifs dans tous les menus, au même
       endroit. Leur valeur est unique (indice 0 au lieu de la ligne : coderIdx) ; coders_for_menu règle
       leurs maxima et leurs pointeurs à l'entrée de chaque menu ; menuLineDsp les traite avant le
       switch du type de menu (puis varChge = false).

   8.d Changement de ligne : menuLineChange permet à un menu dont les pointeurs dépendent de la ligne (menu
       canal du séquenceur) de les recalculer, puis les coders sont rechargés avec les valeurs de la
       nouvelle ligne.

   8.e Switchs : celui du coder 0 ramène au menu précédent ; dans un menu de 1er niveau (menuLevel = 1),
       SUB_MENU_SWITCH ouvre le sous-menu de la ligne (subMenu, selon le type de menu : menu canal pour un
       séquenceur) ; au retour, le menu parent refait son coderSetup et se réaffiche. À chaque entrée dans
       un menu, les coders sont rechargés depuis les tables var. Le mode scope est débranché pour l'instant.


   -----------------------------------------------------------------------------------------------------
   9. Ajouter un objet : la liste des endroits à modifier
   -----------------------------------------------------------------------------------------------------
   9.a objects.def : son nom ; [objet]_inputs_names.def et [objet]_outputs_names.def : ses entrées et
       sorties ; update_types.def : un type de mise à jour par entrée.
   9.b const.h : ses constantes, son paragraphe d'enum d'entrées et de sorties, ses TOTAL_xxx dans
       TOTAL_INPUTS_REAL et MAX_OUTPUTS_REAL.
   9.c input_tables_management.cpp : les noms de ses entrées et sorties, son paragraphe dans
       init_objects_inputs et init_objects_outputs, ses cases dans update_inputs.
   9.d son fichier : ses variables, sa fonction d'init, ses fonctions setXxxCoders et setXxx, son handler
       (et son appel dans l'interruption à 1 kHz s'il en a besoin) ; son .h : les prototypes.
   9.e menus.cpp : l'enum de ses coders, ses tables var dans menus_init, son case dans menuLineDsp (et
       title_dsp) ; boumboum.cpp : ses tables de coders, de maxima et var, son appel de coders_for_menu.
   9.f util.cpp : l'appel de son init dans setup().
   ----------------------------------------------------------------------------------------------------- */

#endif // _CTL_VALUES_H_

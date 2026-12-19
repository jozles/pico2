#ifndef _CTL_VALUES_H_
#define _CTL_VALUES_H_

/* =====================================================================================================
   Les valeurs de commande : coders, entrées, sorties de contrôle, et leur traitement
   (fichier d'explications seulement : aucun code, il n'est inclus nulle part ; voir aussi fillvoices.h
   pour la production du son, menu_doc.h pour les menus, effets.h pour les réglages de l'écho et de la
   réverbération)

   Fichiers : input_tables_management.cpp (tables des entrées et sorties, update_inputs),
              frequences.cpp (ctlCombine, voices, LFO, filtre), adsr.cpp et adsr_shape_tables.cpp (ADSR), miscControls.cpp (LFM, écho,
              réverbération, touch buttons), sound_level_management.cpp (niveaux), sequencer.cpp,
              menus.cpp et boumboum.cpp (saisie par les coders), util.cpp (interruption à 1 kHz)
   ===================================================================================================== */


/* -----------------------------------------------------------------------------------------------------
   1. Les signaux de contrôle
   -----------------------------------------------------------------------------------------------------
   1.a Toute sortie de contrôle est un int16_t ; c'est l'entrée qui le reçoit qui l'interprète :
       - bipolaire : −0x7fff..0x7fff (ondes des LFO) ;
       - unipolaire : 0..0x7fff (forme de l'ADSR, niveaux) ;
       - gate : 0 ou 0x7fff (ADSR_GATE, touch buttons, gates du séquenceur).
       ADSR_GATE n'est envoyée qu'à son changement : une entrée branchée entre-temps la reçoit au
       changement suivant.
       Prévu (TDL 3,2) : pour chaque sortie de LFO, une seconde sortie unipolaire (0..0x7fff). La sortie
       de niveau du LFM (LMUXL, § 3.d) est unipolaire.

   1.b Une sortie arrive brute à l'entrée (update_inputs, § 5) : le recadrage (décalage) et
       l'atténuation sont faits par la fonction setxxxxyyyy de l'objet qui reçoit (§ 3 et § 4).

   1.c Déclenchement (gates) : sur le passage du seuil ctl_input_tlev[] (1 par défaut), dans le sens
       donné par ctl_input_trig[] (§ 6).


   -----------------------------------------------------------------------------------------------------
   2. Les coders
   -----------------------------------------------------------------------------------------------------
   2.a Coder de base standard : 0..MAX_CODER_VAL (255), utilisé décalé de CODER_BASE_SHIFT (7) :
       255 donne 0x7f80, la même échelle 16 bits que l'entrée atténuée. Utilisé par le LFM, le niveau
       et les pas des séquenceurs.

   2.b Coder d'atténuation : 0..MAX_ATT_CODER_VAL (256) ; il multiplie la valeur de l'entrée, puis le
       produit est décalé de MAX_ATT_CODER_SHIFT (8) : à 256 l'entrée passe entière, à 0 elle est coupée.

   2.c Coders particuliers (valeur maxi, conversion) :
       - fréquence d'une voice : 0..8447, 11 octaves de 768 pas (64 pas par demi-ton) ; calcFreq ;
       - fréquence d'un LFO : 0..9983, 13 octaves de 768 pas, 13 octaves sous les voices (÷ 8192) ;
       - coupure du filtre : 0..7680, 10 octaves de 768 pas ; table filterGTab ;
       - rapport cyclique : 0..MAXCODER_RC, le milieu (MAXCODER_RC / 2) = symétrique ;
         le code lit cycleR & 63 : le cran MAXCODER_RC (64) donne le même son que le cran 0 ;
       - durées (ADSR, écho, réverbération) : 0..127 (DUR_ECH_NB − 1), courbe yTableQ16 (tirée d'un tableau Excel) ;
         ADSR : de 2 ms à 13,1 s ;
       - niveaux (onde, gain d'une voice, niveau général du synthé, envois et retours de l'écho et de la
         réverbération) : 0..63 (LEVEL_STEPS − 1), 0 = coupé, 63 = gain unité ; le coder donne une
         position, levelLaw la convertit en amplitude (§ 3.d) ;
       - niveau de sustain de l'ADSR : 0..63 (ADSR_MAX_LEVEL_CODERS = LEVEL_STEPS − 1), loi LAW_VOL comme
         les autres niveaux (setAdsrLev, adsr.cpp) ;
       - forme de l'attaque, du déclin, du relâchement de l'ADSR : 0..2 (ADSR_SHAPES_NB − 1) : 0 rc à
         creux, 1 demi-sinus à creux, 2 marches ; creux : 0..30 (ADSR_CREUX_CODER_MAX), 15 = droite, 0,1
         par cran (ADSR_CREUX_UNIT 10) ; pas d'entrée externe pour l'instant (setAdsrShapeCoders, § 3.e) ;
       - réinjection de l'écho, brillance de la réverbération : 0..63 ;
       - résonance du filtre : 0..255.
       Certains paramètres n'ont pas d'entrée externe et n'ont donc qu'un coder.

   2.d Accélération, gros pas et maxima des coders : voir menu_doc.h § 1 et § 4.


   -----------------------------------------------------------------------------------------------------
   3. Le calcul d'une entrée : ctlCombine (frequences.cpp)
   -----------------------------------------------------------------------------------------------------
   3.a valeur = coder + ((entrée >> décalage) × atténuateur) >> MAX_ATT_CODER_SHIFT,
       bornée à [mini, maxi]. Seul le résultat final est borné, jamais les calculs intermédiaires.

   3.b Décalage d'entrée d'une grandeur en pas : 15 − log2(nombre de pas). Une entrée à pleine échelle,
       atténuateur à fond, parcourt alors toute la plage de la grandeur. Valeurs utilisées :
       - fréquences (voices, LFO, filtre) : 3, soit 6144 unités par octave sur un signal : un signal à
         pleine échelle couvre ±5,3 octaves ;
       - rapport cyclique : 9 (un tour complet des 64 positions, sur 33 tables) ;
       - durées (ADSR, écho, réverbération) : 8 (128 pas) ;
       - réinjection de l'écho, brillance de la réverbération : 9 (64 pas) ;
       - résonance du filtre : 7 ;
       - niveaux (ondes, gain, niveau général, envois, retours, sustain de l'ADSR) : 0 : l'entrée atténuée s'ajoute à la
         position du coder (§ 3.d) ;
       - coders de base standard (LFM, séquenceurs) : coder << CODER_BASE_SHIFT +
         (entrée × atténuateur) >> MAX_ATT_CODER_SHIFT, sans décalage de l'entrée.

   3.c La « normalisation » par entrée est abandonnée (ctl_input_norm reste en commentaire, exprès).
       Un module commun de lois (lin, log, exp...) est prévu pour plus tard (TDL 7,8). Les niveaux ont déjà leur loi (§ 3.d) ;
       les coders de base standard (§ 2.a) restent linéaires.
       ctlCombine devra passer dans un futur fichier dynamic_tools (TDL).

   3.d Les niveaux (sound_level_management.cpp) :
       - position = (coder << LEVEL_POS_SHIFT (9)) + entrée atténuée, bornée à 0..LEVEL_POS_MAX (0x7fff) ;
       - levelLaw(loi, position) donne l'amplitude en Q16 (int32) : LEVEL_UNITY_Q16 (0x7fff << 16) est le
         gain unité, atteint au pas 63 ; interpolation linéaire entre les 64 pas d'une table (levelTab) ;
       - la courbe en dB d'une loi est une cubique (Hermite) fixée par sa plage et la taille de son premier
         et de son dernier pas : LAW_VOL (ondes, gain des voices, niveau général, sustain de l'ADSR) : VOL_RANGE_DB (69),
         VOL_STEP_LOW_DB (0,5), VOL_STEP_HIGH_DB (0,8) ; LAW_FX (envois et retours des effets) :
         FX_RANGE_DB (30), FX_STEP_LOW_DB (0,8), FX_STEP_HIGH_DB (0,2) ;
       - une entrée de niveau ajoute donc des positions, à peu près des dB ; levelPos est l'inverse de
         levelLaw : l'ADSR envoie la position qui donne l'amplitude de sa courbe (§ 3.e) ;
       - les envois et retours restent sur l'échelle 0..0x7fff : levelLaw(LAW_FX, position) >> 16 ;
       - le LFM a 2 sorties (lfm_outputs_names.def), utilisables en même temps :
         LMUXO (« OUT ») : mélange × gain (entrée 0) / 32768, pour les fréquences, rapports cycliques,
         coupures... ; sur une entrée de niveau, ce produit agit sur une position : la profondeur de la
         modulation en dB dépendrait du gain ;
         LMUXL (« LEV ») : sortie de niveau ; mélange et gain sont lus comme des positions, leurs
         amplitudes (levelLaw, LAW_VOL) sont multipliées, puis levelPosQ16 rend la position du produit :
         un produit d'amplitudes est une somme en dB, la profondeur d'une modulation en dB ne dépend pas
         du gain (un ADSR sur l'entrée 0 agit comme un VCA, comme en v1.5b) ; calculée seulement si une
         entrée y est connectée ; gain unité : coder de l'entrée 0 à MAX_CODER_VAL (255).

   3.e Les formes de l'ADSR (adsr.cpp) : calculées sur l'amplitude, puis levelPos (LAW_VOL) donne la
       position envoyée (ADSR_SHAPE) ; x = avancement dans l'étape (0..1), c = creux (−1,5..+1,5) :
       - rc à creux : (1 − e^(−a·x)) / (1 − e^(−a)), a = c × 2,66 ; c = +1 : le rc de la v1.5d (écart
         0,14 %) ; c = 0 : droite ; −c : symétrique de +c par le centre (1 − f(1 − x)) ;
       - demi-sinus 180° à creux : chaque moitié des valeurs est courbée par un arc (Bézier rationnelle,
         poids w = tan(|c'| × 90°), au plus 8, c' = crans / 15), les deux moitiés en sens opposés ;
       - marches : n = max(2, 1 + |crans|) paliers (2..16), valeur = floor(x × n) / (n − 1) ;
       - déclin et relâchement : la même forme en miroir (1 − forme) ; rcCurve est retirée ;
       - tables : adsrShapeFlash[3 formes][31 crans][257 points] (uint16, 47,8 Ko en flash), dans
         adsr_shape_tables.cpp, généré sur PC par adsr_shape_gen.cpp (à relancer si une formule ou une
         constante change) ; un coder de forme ou de creux ne fait que changer un pointeur ;
         l'interruption lit la flash directement (adsrShapeVal, interpolation linéaire).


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

   4.e Les valeurs calculées sont lues par les producteurs : fillVoices une fois par tampon (11,6 ms ; voir fillvoices.h § 1),
       les handlers de l'interruption à 1 kHz à leur propre cadence (§ 7).


   -----------------------------------------------------------------------------------------------------
   5. La chaîne des entrées et des sorties (input_tables_management.cpp)
   -----------------------------------------------------------------------------------------------------
   5.a Les objets (voices, LFO, ADSR, touch buttons, LFM, écho, réverbération, séquenceurs) sont des boîtes
       munies d'entrées et de sorties ; le nombre maxi d'entrées et de sorties est le même pour tous les objets
       d'un type. Chaque entrée de chaque objet a un identifiant unique, indice des tables ctl_input_xxx[] :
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

   6.c Utilisé par l'entrée start de l'ADSR (montée, seuil ADSR_START_TLEV = 1 : une gate de 0 à
       0x7fff, ou un LFO qui passe du négatif au positif, déclenche ; adsrStart, adsr.cpp : le front
       opposé est la fin de la gate du mode gate ; avec les deux fronts il n'y a pas de fin de gate et le
       mode gate fonctionne en trig), par l'entrée STOP de l'ADSR (même réglage ; adsrStop : relâchement
       tout de suite depuis le niveau atteint, sans auto-retrig à sa fin), et par les entrées start/stop
       (SEQ_ST_) et horloge (SEQ_CK_) des séquenceurs (montée par défaut, seuil SEQ_TRIG_TLEV = 1).
       Horloge : le front actif joue le pas suivant si le séquenceur tourne, le front opposé coupe les
       gates ; avec les deux fronts, chacun joue un pas.


   -----------------------------------------------------------------------------------------------------
   7. Les cadences (interruption à 1 kHz, pwm_irq_handler, util.cpp)
   -----------------------------------------------------------------------------------------------------
   7.a Chaque ms : compteur millisCounter, lecture des coders, de leurs switchs et des touch buttons
       (coderTimerHandler), LFO et ADSR à leur cadence (§ 7.b), lfmScopeHandler,
       glissement des niveaux des coders (ampGlideTick), glissement de la coupure du filtre (filterGlideTick),
       LED WS2812 (bb_leds_handler : transfert par DMA toutes les WS_REFRESH_MS (10) ms si une LED a
       changé ; le codage des LED se fait hors interruption, par setWsLeds, sauf les LED des ADSR, codées par
       adsrHandler).

   7.b Toutes les 10 ms : LFO (lfosHandler), étalés sur le tour de 10 ms (le LFO l est calculé à la ms l modulo 10 du tour,
       au plus 2 LFO par ms avec 16 LFO) ; toutes les 2 ms : ADSR (adsrHandler). Leurs sorties
       passent par update_inputs : toute la chaîne des entrées tourne donc dans l'interruption.

   7.c Glissements des niveaux et de la coupure du filtre : voir fillvoices.h § 4.b et § 9.b.


   -----------------------------------------------------------------------------------------------------
   8. La saisie dans les menus (menus.cpp, boumboum.cpp)
   -----------------------------------------------------------------------------------------------------
   Voir menu_doc.h.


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

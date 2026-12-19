#ifndef _MENU_DOC_H_
#define _MENU_DOC_H_

/*  ******************** Menus : fonctionnement (documentation seule, aucun code) ********************

    Fichiers : boumboum.cpp (boucle principale, tables de chaque menu), menus.cpp (boucle commune, traitements,
    affichages), menu.def (liste du menu général), const.h (numéros de coders et constantes des menus)

    ===== 1. Organisation générale =====

    La boucle de main (boumboum.cpp) appelle sans fin le menu général : coders_for_menu de type MENU0____, dont la
    liste vient de menu.def ; il renvoie la ligne choisie et un switch appelle le menu correspondant.

    Chaque menu a dans boumboum.cpp 3 tables de CODER_NB (18) éléments :
        menuXxxCoders[]     valeur courante de chaque coder, écrite par l'interruption des coders
        menuMaxXxxCoders[]  maximum de chaque coder, valeur incluse (0 : coder inutilisé)
        xxxVar[]            pour chaque coder k >= 1, var[k-1] pointe sur une table uint16_t indexée par la ligne du
                            menu (la valeur du coder pour chaque ligne) ; nullptr : coder ignoré
    RÈGLE : l'interruption lit et écrit les CODER_NB coders quel que soit le menu affiché ; toutes les tables
    données à coderSetup() ont CODER_NB éléments.

    menus_init (menus.cpp) : branche les tables var de chaque menu, recopie les coders des voices et des lf mux
    dans leurs tables de copie (vceTempLoad, lfmTempLoad), initialise les switchs, les LED des touch buttons,
    puis le menu mapping (mappingMenuInit). Les coders ne sont pas préchargés : coders_for_menu les charge à
    l'entrée de chaque menu.

    Tables de copie : les coders des voices sont dans la structure Voice, ceux des lf mux sont dans lfmCoder et
    lfmCoderAtt ; var pointe donc sur des copies (tempVceXxx[voice], tempLfmCoders[2*entrée(+1)][lf mux]),
    recopiées depuis l'objet à chaque changement de ligne (menuLineChange). Un objet réglé ailleurs (tests) est
    ainsi toujours montré avec ses propres valeurs. Les autres menus pointent directement sur les tables des
    objets (lfos, adsr, echo, reverb, séquenceurs).

    ===== 2. coders_for_menu : la boucle commune =====

    À l'entrée :
        menuLevel++ (1 : menu de premier niveau)
        coders du niveau général branchés : GLCODER (14) et GLCODERATT (13), présents dans tous les menus, valeur
            unique (indice 0, voir coderIdx) ; GLCODER 0..LEVEL_STEPS-1 (63), gain unité au pas 63 (loi LAW_VOL,
            ctl_values.h § 3.d)
        menuCodersReload : les coders prennent les valeurs de la ligne (menuLineChange d'abord)
        coderSetup : tables passées à l'interruption
        fullMenuDsp : écran effacé, titre (title_dsp), toutes les lignes, la ligne courante en vidéo inverse
    À chaque tour :
        fillVoices, LED, debug_ticker
        switchs (tst_switchs_, SWIGNORE (500) ms au minimum entre deux appuis) :
            switch du coder 0 : retour, la fonction renvoie la ligne
            SUB_MENU_SWITCH (15) dans un menu de premier niveau qui a un sous-menu : subMenu, puis rechargement et
                réaffichage complet au retour
            autre switch : menuSwitch (action propre au menu), puis réaffichage de la ligne
        touch buttons : MUTE_TBUT (6) coupe ou relance le son ; SEQ_TBUT (7) bascule seulement sa LED
        seqPoll : LED des pas ; dans le menu séquenceurs, ligne d'un séquenceur démarré ou arrêté réaffichée
        coder 0 : changement de ligne (ancienne ligne en normal, menuCodersReload, nouvelle ligne en inverse, titre)
        coder k >= 1 avec var[k-1] : si sa valeur diffère de la table, elle y est rangée, puis menuLineDsp
            (VAR_CHANGE) applique le réglage et réaffiche la ligne ; si menuLineDsp le demande (menuReloadRequest),
            les coders sont rechargés

    ===== 3. menuLineDsp : traitement et affichage d'une ligne =====

    D'abord GLCODER et GLCODERATT (setSynthLevelCoders), pour tous les menus (puis varChge = false).
    Puis selon le type de menu : si un coder a changé, appel de la fonction setXxxCoders de l'objet, puis
    formatage de la ligne.
    Affichage : police 1, y = ligne x 25 + begline (34) ; menu général : pas de 18 pixels depuis begline_menu0 (3) ;
    VOICES_FI : display11 ; VOICES_AM, LMUX_____, SEQCHAN__ et MAPPING_2 affichent eux-mêmes leur ligne (chanBuf
    ou fonctions du mapping), puis sortent.

    Fonctions annexes (menus.cpp) :
        menuLineChange      prépare les tables var de la nouvelle ligne (segment du canal pour SEQCHAN__, copies
                            vceTempLoad pour les voices, lfmTempLoad pour les lf mux)
        menuCodersReload    recharge les coders depuis var
        subMenu             ouvre le sous-menu de la ligne ; renvoie true s'il y en a un (sinon le switch va à
                            menuSwitch)
        menuSwitch          actions des switchs propres à chaque menu
        title_dsp           titre : état du son, tb7, niveau général (coder et dB)
        tbChge              changement d'un touch button et de sa LED

    ===== 4. Coders : règles communes =====

    L'interruption garde chaque coder entre 0 et son maximum (inclus) ; accélération quand on tourne vite (x4,
    x16, puis x CODER_ACC_MAX (64), limité au maximum / 64).
    Coder de fréquence (maximum >= CODER_PITCH_MIN_MAXI (1024)) : touch button CODER_COARSE_TOUCH (0) tenu, un
    demi-ton (CODER_COARSE_PITCH (64)) par cran.
    Les plages et conversions des valeurs de chaque coder : voir ctl_values.h § 2.

    ===== 5. Les menus, coder par coder (le coder 0 choisit la ligne partout) =====

    Menu général (MENU0____) : coder 0 seul ; MENU0_NB-1 (13) lignes, sans défilement.

    voices freq (VOICES_FR, une ligne par voice) :
        1 fréquence ; 2 rapport cyclique ; 3 atténuateur de l'entrée de fréquence ; 4 atténuateur de l'entrée de
        rapport cyclique

    voices ampl (VOICES_AM) : coders par paires, niveau (0..WAVE_LEVEL_STEPS-1 (63)) puis atténuateur de l'entrée
    (0..MAX_ATT_CODER_VAL (256)) :
        1/2 sinus ; 3/4 triangle ; 5/6 dent de scie ; 7/8 carré ; 9/10 bruit blanc ; 11/12 bruit rose
        ligne en police 0 : voice puis « niveau/atténuateur » de chaque onde

    voices filt (VOICES_FI) :
        1 fréquence de coupure ; 2 son atténuateur ; 3 atténuateur du niveau d'entrée ; 4 résonance ;
        5 son atténuateur

    voices eff (VOICES_EF) :
        1 envoi écho ; 2 son atténuateur ; 3 envoi réverbération ; 4 son atténuateur ; 5 gain de la voice ;
        6 son atténuateur ; niveaux 1, 3, 5 : 0..WAVE_LEVEL_STEPS-1 (63) ; envois en loi LAW_FX, gain en loi
        LAW_VOL (unité au pas 63)

    lfos (LFOS_____) :
        1 fréquence ; 2 rapport cyclique ; 3 et 4 leurs atténuateurs (2e ligne du titre)

    adsrl (ADSRL____, une ligne par ADSR, MAX_ADSR (16)) :
        1 attaque ; 2 déclin ; 3 maintien ; 4 relâchement (durées) ; 5 à 8 leurs atténuateurs ;
        9/10 forme/creux du déclin ; 11/12 forme/creux du relâchement ; 15/16 forme/creux de l'attaque ;
        formes 0..ADSR_SHAPES_NB-1 (2) : 0 rc, 1 demi-sinus, 2 marches ; creux 0..ADSR_CREUX_CODER_MAX (30),
        affiché −15..+15 (0 = droite) ; voir ctl_values.h § 3.e ; 13 et 14 restent GLCODERATT et GLCODER ;
        17 niveau de sustain (0..ADSR_MAX_LEVEL_CODERS (63), loi LAW_VOL)
        switchs des coders 1 à 4 (menuSwitch, adsrModeSwitch) : chacun bascule un mode (AdsrModes, adsr.h) :
            1 R auto-retrig ; 2 M masquage des starts pendant un cycle ; 3 G gate (palier tenu tant que STAR est
            haute) ; 4 L reprise de l'attaque au niveau atteint (sinon à 0)
        pas de coder pour l'atténuateur du sustain ni pour les entrées de forme et de creux (proto)
        affichage : police 1, 2 lignes par ADSR, ADSR_PER_PAGE (4) ADSR par page (menuPageLines) ; un
            changement de ligne vers une autre page réaffiche tout (fullMenuDsp) :
            ligne 1 : « n A durée/att D durée/att S durée/att R durée/att »
            ligne 2 : « A forme creux D forme creux R forme creux L niveau » puis les modes
        modes : une lettre par mode actif, « - » sinon (« ---L » au démarrage)
        titre : ligne 1 « ADSR n » et l'état du son ; ligne 2 : durées A D S R, niveau, modes, à largeur
            fixe, complétée par des espaces (title_dsp, aussi appelé après un switch)

    lf mux (LMUX_____) : pour chaque entrée i (0..LFM_INPUTS_NB-1 (3)) : coder 2i+1 niveau, coder 2i+2 atténuateur
        (entrée 0 : gain général ; entrées 1 à 3 : signaux mélangés) ; 2 sorties, choisies dans le mapping :
        OUT et LEV (sortie de niveau : voir ctl_values.h § 3.d)
        ligne en police 1 : lf mux puis « niveau atténuateur » de chaque entrée

    echo (ECHOs____) : 1 durée ; 2 son atténuateur ; 3 injection ; 4 son atténuateur ; 5 retour
        (0..WAVE_LEVEL_STEPS-1 (63), loi LAW_FX) ; 6 son atténuateur

    reverb (REVERb___) : même schéma avec durée, brillance, retour

    sequencers (SEQ______, une ligne par séquenceur) :
        1 niveau ; 2 son atténuateur
        SEQMODE (15) mode ; son switch (SUB_MENU_SWITCH) ouvre le sous-menu des canaux
        SEQSTEPSNB (16) nombre de pas, 1..SEQ_STEP_NB (32) (une valeur 0 du coder est ramenée à 1) ;
            son switch (SEQ_START_STOP_SW) démarre ou arrête le séquenceur
        switch SEQ_RESET_SW (17) : retour au début du parcours du mode
        ligne : triangle rouge si le séquenceur tourne, niveau, atténuateur, pictogramme du mode, nombre de pas

    sous-menu des canaux (SEQCHAN__, une ligne par canal du séquenceur curSeq) :
        CHANSTEP0.. (1 à SEQ_SEG_STEPS (8)) niveaux des pas du segment courant ; leurs switchs allument ou
            éteignent les gates
        CHANSEG (15) segment courant ; son switch allume ou éteint le canal
        ligne en police 0 : canal, marche/arrêt, segment, puis niveau et gate de chaque pas

    I/O mapping (MAPPING__, ancien menu, sa propre boucle coders_for_mapping) : liste défilante de toutes les
    entrées ; coder 1 sortie (branchée immédiatement) ; coders 3 à 5 décalage, mode et seuil de déclenchement

    ===== 6. I/O map 2 (MAPPING_2, nouveau mapping) =====

    Lignes : MM_IN_LINE (0) une entrée, en haut ; MM_OUT_LINE (1) une sortie, en dessous ; le menu s'ouvre sur
    l'entrée. Champs de chaque ligne :
        MM_OBJ_CODER (15)       type d'objet (objects.def)
        MM_NUMOBJ_CODER (16)    numéro de l'objet
        MM_NUMIO_CODER (17)     numéro de l'entrée (ligne 0) ou de la sortie (ligne 1)
    Tables : mappingObj[], mappingObjNum[], mappingIoNum[] (indice = ligne) ; champ vide : MM_EMPTY (0xFF).

    Saisie :
        les types sans l'entrée (ligne 0) ou la sortie (ligne 1) nécessaire sont sautés, dans le sens de rotation
        au changement de type, les numéros sont gardés, ramenés au maximum du nouveau type
        champ vide : maximum des coders à MM_EMPTY+1, le premier cran, dans un sens ou dans l'autre, choisit le
            premier type valide (numéros à 0)
        un changement de l'entrée charge en ligne 1 la sortie qui l'alimente (champs vides si aucune)

    Switch de MM_OBJ_CODER, les 6 champs renseignés :
        entrée déjà reliée à la sortie affichée : déconnexion (la ligne 1 reste affichée ; ctl_input_srce remis à
            0, comme au démarrage)
        sinon : déconnexion de sa sortie actuelle s'il y en a une, puis connexion à la sortie affichée
        modifier la ligne 1 ne change aucune connexion

    Affichage (de haut en bas) :
        titre
        cadre de l'entrée : 1 pixel, toute la largeur, en MM_FRAME_Y(0) (32), MM_FRAME_H (36) de haut (cadre, 1
            pixel noir, texte police MM_FONT (2), 1 pixel noir, cadre) ; MM_COL_FREE (vert) sans connexion,
            MM_COL_LINKED (bleu clair) si l'entrée est connectée
        3 triangles vers le haut (mmUpPict, MM_UP_PICTO_W x MM_UP_PICTO_H (15 x 8)), un au-dessus de chaque champ
            de la sortie (type, numéro d'objet, numéro de sortie) ; chacun allumé quand son champ est égal à celui
            de la sortie qui alimente l'entrée (conditions indépendantes) ; jaunes, bleus quand les 3 sont allumés
        cadre de la sortie en MM_FRAME_Y(1) (78) ; bleu clair si la sortie alimente au moins une entrée
        liste des entrées alimentées par cette sortie, en police 0 depuis MM_LIST_Y (116), MM_LIST_LINES (12)
            lignes : l'entrée de la ligne 0 en premier, en jaune, puis les autres dans l'ordre des types ;
            s'il y en a trop, la dernière ligne est « ... »
        les triangles et la liste ne sont redessinés que si l'entrée, la sortie ou les connexions ont changé
        (mmLinksDsp ; fullMenuDsp force un nouveau tracé)

    ===== 7. Limites connues =====

    mode scope débranché
    mapping non adapté au ST7789 (pas de cadres ni de triangles)
    réglage des entrées (décalage, déclenchement, seuil) seulement dans l'ancien mapping (TDL Menus 1)
    menus écho et réverbération à regrouper (TDL Menus 2)
    voices freq : un maximum est défini pour le coder 5 (ancien gain), sans table var : coder ignoré

    *****************************************************************************************************/

#endif // _MENU_DOC_H_

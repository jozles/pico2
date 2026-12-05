#ifndef _FILLVOICES_H_
#define _FILLVOICES_H_

/* =====================================================================================================
   Fonctionnement de la production du son : fillVoices et tout ce qu'elle appelle
   (fichier d'explications seulement : aucun code, il n'est inclus nulle part)

   Fichiers : frequences.cpp (voices, filtre, niveau général), miscControls.cpp (écho, réverbération),
              sound_level_management.cpp (niveaux des ondes, gain des voices, niveau général)

   Notations utilisées ci-dessous
     - Qn : nombre entier qui représente une valeur à n bits de partie fractionnaire (Q16 : 65536 = 1,0).
     - échantillon : une valeur de son, 44100 par seconde et par canal (gauche, droite).
     - tampon (buffer) : 512 échantillons stéréo = 11,6 ms de son ; il y en a 2, l'un est lu par le DMA
       pendant que l'autre est rempli.
     - sous-bloc : quart de tampon, 128 échantillons = 2,9 ms ; certains réglages changent une fois par
       sous-bloc.
     - rampe : passage progressif d'une valeur à une autre, échantillon par échantillon ou sous-bloc par
       sous-bloc, pour qu'aucun réglage ne produise un saut (un saut s'entend comme un clic).
   ===================================================================================================== */


/* -----------------------------------------------------------------------------------------------------
   1. Enchaînement général
   -----------------------------------------------------------------------------------------------------
   1.a fillVoices() est appelée sans cesse par la boucle principale (menus, tests, affichage...).
       Si les 2 tampons sont libres en même temps, le DMA a manqué de données : i2sUnderruns est
       incrémenté (glitch audible). Chaque tampon libre est rempli par fillVoiceBuffer.

   1.b fillVoiceBuffer(tampon) :
       1. met le tampon à 0 (blank_, environ 12 µs) ;
       2. relève le pas de phase de toutes les voices d'un coup, interruptions masquées : des voices
          accordées pareil avancent ensemble, l'interruption à 1 kHz ne peut pas changer une fréquence
          entre deux voices ;
       3. appelle fillVoiceBuffer_mono pour chaque voice, l'une après l'autre : chacune ajoute son son au
          tampon et ses envois aux bus d'écho et de réverbération (§ 2 à 5) ;
       4. echoProcess : ajoute l'écho (§ 6) ;
       5. revbProcess : ajoute la réverbération (§ 7) ;
       6. synthLevelApply : multiplie tout le tampon par le niveau général du synthé (§ 8) ;
       7. marque le tampon comme plein (i2s_buf_free[n] = false).
       TST_PIN est à 1 pendant chaque voice, puis pendant les étapes 4 à 6 : à l'oscilloscope on voit le
       temps de chaque partie.

   1.c Budget de temps : un tampon dure 11,6 ms. Mesures relevées (une voice, filtre actif) : sinus seul
       262 µs ; + bruit 312 µs ; + dent de scie 318 µs ; tout allumé 370 µs. Objectif : moins de 410 µs
       par voice, résonance, écho et réverbération compris, pour 24 voices.

   1.d fillVoiceBuffer_mono masque les interruptions pendant toute la voice (quelques centaines de µs) :
       les réglages qu'elle lit ne peuvent pas changer en cours de route ; l'interruption à 1 kHz est
       simplement retardée d'autant.


   -----------------------------------------------------------------------------------------------------
   2. fillVoiceBuffer_mono : la phase de l'oscillateur
   -----------------------------------------------------------------------------------------------------
   2.a Une période d'onde = 2048 points de table (BASIC_WAVE_TABLE_LEN). La phase est un entier 32 bits :
       ses 11 bits du haut sont l'indice dans la table (phase >> 21), les 21 autres sont la fraction.
       Le dépassement du mot 32 bits fait le tour de la période sans aucun test.

   2.b Pas de phase = 2048 × fréquence / 44100 points par échantillon, multiplié par 2^21
       (setVoiceSteps). Il est calculé hors de la production, quand la fréquence change.

   2.c Une première boucle calcule les 512 indices du tampon (déroulée par 4) dans
       voicesScopeDataBuffer ; le reste de la voice les relit.


   -----------------------------------------------------------------------------------------------------
   3. Les ondes et les bruits (oscBlock, une fois par sous-bloc)
   -----------------------------------------------------------------------------------------------------
   3.a Tables « rc » (rc_33tables) : 33 tables d'une demi-période (1024 points), une par rapport
       cyclique. cycleR (0..63) choisit la table : 0..32 directement, 33..63 la table 64 − rc lue à
       l'envers. La 2e demi-période est la 1re lue à l'envers avec le signe inversé : un seul calcul
       d'indice et de signe par échantillon (masque, sans test).

   3.b Sinus et triangle sont lus dans la table rc de la voice. La dent de scie est le triangle de la
       table 0, le même pour tous les rc (SAW_FROM_TABLE = 1 ; à 0 elle serait calculée comme une droite,
       sans lecture de table).

   3.c Carré : comparaison de l'indice brut (0..2047) à un seuil sqrTh. Le seuil visé vient de la
       position du sommet du triangle de la table rc (rcPeak) ; il est limité à une largeur mini de 10 %
       de la période (SQR_MIN_WIDTH) et d'au moins 4 échantillons ; dans l'aigu, quand cette limite
       dépasse la demi-période, le carré reste symétrique. Le seuil glisse vers sa cible de la moitié de
       l'écart à chaque sous-bloc. Les 2 niveaux du carré sont calculés pour que sa moyenne soit nulle
       (pas de composante continue), puis multipliés par l'amplitude une fois par sous-bloc.

   3.d Bruit blanc : générateur xorshift32 propre à chaque voice (son état est gardé d'un tampon à
       l'autre), un nombre nouveau par échantillon. Bruit rose : passe-bas à 1 pôle du bruit blanc
       (coefficient 0,98). C'est une approximation : coupure vers 140 Hz puis pente de 6 dB par octave,
       alors qu'un vrai bruit rose a une pente de 3 dB par octave sur toute la bande.

   3.e Amplitudes : les cibles (newBasicWaveAmpl, 0..0x7fff) sont écrites par setVoiceAmpl (coder lissé
       + entrée de modulation, voir § 9) ; fillVoiceBuffer_mono les lit une fois par tampon.
       - sinus, triangle, dent de scie : rampe échantillon par échantillon (Q16) ; chaque sous-bloc finit
         exactement au quart, à la moitié, aux trois quarts puis à la cible ;
       - carré et bruits : 4 marches par tampon, une par sous-bloc ;
       - au tout premier tampon d'une voice, les ondes montent de 0 à leur cible pendant le 1er sous-bloc.

   3.f Spécialisation : les 5 ondes « coupables » (triangle, dent de scie, carré, blanc, rose) forment un
       masque de 5 bits ; OSC_DISPATCH choisit une des 32 boucles compilées d'avance, dans lesquelles
       les ondes à 0 n'existent pas : aucun test par échantillon. Le sinus est toujours calculé
       (piste de performance : le mettre aussi dans le masque).

   3.g Le résultat de chaque échantillon (somme des ondes × amplitudes) est rangé dans voiceTmp.


   -----------------------------------------------------------------------------------------------------
   4. Le filtre (2 sections en cascade, réglages rafraîchis à chaque sous-bloc)
   -----------------------------------------------------------------------------------------------------
   4.a Type : passe-bas Butterworth du 4e ordre, fait de 2 sections du 2e ordre « à variables d'état »
       (chaque section garde 2 états d'un échantillon à l'autre, filter.z[0..3]). Surtension des
       sections : Q1 = 0,54 et Q2 = 1,31. Résultat : −3 dB à la fréquence de coupure, puis une pente de
       24 dB par octave.

   4.b Coupure : filterCode (768 pas par octave, comme les fréquences des oscillateurs) donne
       g = tan(π × fc / 44100) par la table filterGTab (Q28) ; les 6 coefficients des 2 sections sont
       recalculés en flottant une fois par sous-bloc (filterCoefs). Le code de coupure glisse vers sa
       cible (passe-bas de 160 ms sur le code, donc en octaves : filterGlideTick, chaque ms) ; pas de
       glissement pendant les 1,5 premières secondes.

   4.c Résonance (filterRes 0..255) : elle diminue l'amortissement de la 2e section ; à 255 cet
       amortissement est nul et le filtre peut osciller seul. Les états de la 2e section sont limités à
       ±2^28 (ssat29) pour qu'un fort signal résonant ne déborde pas.

   4.d Entrée du filtre : voiceTmp est ramené à l'échelle du filtre (>> 7, soit 8 bits de fraction) et
       multiplié par l'atténuateur d'entrée coderFilterLevAtt / 256 (256 = gain 1), en rampe sur tout
       le tampon depuis la valeur de la fin du tampon précédent.

   4.e Calcul : 4 multiplications « mot haut » (smmulr, smmlar : une instruction du Cortex-M33 chacune)
       par section et par échantillon. La 1re section est calculée pour tout le sous-bloc et réécrit
       voiceTmp ; la 2e relit voiceTmp (piste de performance : fusionner les 2 boucles).


   -----------------------------------------------------------------------------------------------------
   5. Gain de la voice, mélange et envois aux effets
   -----------------------------------------------------------------------------------------------------
   5.a Sortie de la 2e section, y, limitée à ±yMax : jamais plus qu'une voice à pleine échelle (2^23)
       et pas de débordement du produit qui suit.

   5.b Gain de la voice : genAmpl (table amplLevel, pas de 3 dB, 1 = gain unité au pas 1), en rampe
       échantillon par échantillon sur tout le tampon. Échantillon = y × 128 × gain.

   5.c Mélange : l'échantillon est ajouté à gauche et à droite (gauche = droite partout dans le synthé).

   5.d Envois : la moyenne de 2 échantillons (les effets tournent à 22050 Hz) × niveau d'envoi
       (echoLevel, revbLevel, 0..0x7fff) / 65536 est ajoutée au bus de l'écho 0 et à celui de la
       réverbération 0 (les bus gardent ainsi 6 dB de marge de plus que le mélange). Le niveau d'envoi
       change en 4 marches par tampon. Une voice dont le gain ou le niveau d'envoi reste à 0 n'envoie
       rien et ne coûte rien ; une voice qui envoie marque le bus comme utilisé (echoBusUsed, revbBusUsed).

   5.e En fin de voice, les états (filtre, phase, bruits, seuil du carré, niveaux atteints) sont rangés
       pour le tampon suivant.


   -----------------------------------------------------------------------------------------------------
   6. echoProcess (miscControls.cpp) : l'écho
   -----------------------------------------------------------------------------------------------------
   6.a Ligne à retard : bufEcho, 1 s à 22050 Hz, en int16. À chaque pas (2 échantillons du tampon) on lit
       la valeur écrite il y a « retard » pas, et on écrit l'entrée du bus + la valeur lue × réinjection.

   6.b Retard : de 65 ms (pas 0 du coder) à 1 s, sur 128 pas suivant la courbe yTableQ16.
       Réinjection : 64 pas, en perte par répétition sur une échelle logarithmique (30 dB au pas 1,
       0,9 dB, soit ×0,9, au pas du haut), donc chaque pas multiplie le nombre de répétitions audibles
       par le même rapport. Retour : 64 pas sur 30 dB.

   6.c Changement de retard : fondu enchaîné de 46 ms entre l'ancien et le nouveau retard (un retard qui
       bouge sans cesse avance donc par marches de 46 ms). Réinjection et retour : rampe sur le tampon.

   6.d Les valeurs réinjectées sont arrondies vers 0 (q15ToZero), sinon un petit reste négatif tournerait
       pour toujours dans la ligne.

   6.e Retour à 44100 Hz : le 1er échantillon d'une paire reçoit la moyenne de 2 pas, le 2e le pas
       lui-même (interpolation linéaire). Les additions au tampon sont saturées : au-delà de la pleine
       échelle le son reste à la limite au lieu de sauter à l'opposé.

   6.f Arrêt : quand plus rien n'est envoyé et que la sortie est restée sous ECHO_SILENCE (environ
       −72 dB) pendant tout un retard, la ligne est effacée par DMA, sans attendre, et l'écho ne coûte
       plus rien jusqu'au prochain envoi.


   -----------------------------------------------------------------------------------------------------
   7. revbProcess (miscControls.cpp) : la réverbération
   -----------------------------------------------------------------------------------------------------
   7.a Entrée : le bus (>> 8) traverse 2 filtres « passe-tout » en série (113 et 167 pas, gain 0,6). Un
       passe-tout ne change le niveau d'aucune fréquence : il étale les instants d'arrivée, ce qui rend
       la réverbération plus dense.

   7.b Réseau : 8 lignes à retard couplées (397 à 887 pas, 18 à 40 ms, longueurs premières entre elles :
       pas de résonance commune). Chaque ligne reçoit l'entrée + sa propre sortie moins le quart de la
       somme des 8 sorties : chaque ligne nourrit les 7 autres, sans gain ni perte d'énergie dans le
       mélange.

   7.c Durée : RT60 (temps pour perdre 60 dB) de 0,3 s à 5 s sur 128 pas (courbe yTableQ16) ; la
       réinjection de chaque ligne est calculée pour qu'elle perde 60 dB en RT60, quelle que soit sa
       longueur (recalculée seulement quand la durée change).
       Brillance : passe-bas à 1 pôle dans la boucle de chaque ligne (amortissement 0,7 à la brillance 0,
       nul au pas du haut) : les aigus s'éteignent les premiers.

   7.d Sortie : les 8 lignes avec des signes alternés, × retour (64 pas sur 30 dB, rampe sur le tampon),
       >> 9 ; retour à 44100 Hz et additions saturées comme l'écho.

   7.e Arrêt : quand plus rien n'est envoyé et que la sortie est restée sous REVB_SILENCE plus longtemps
       que la plus longue ligne, les lignes sont effacées (environ 40 µs, une fois) et la réverbération
       ne coûte plus rien jusqu'au prochain envoi.


   -----------------------------------------------------------------------------------------------------
   8. synthLevelApply (frequences.cpp) : le niveau général du synthé
   -----------------------------------------------------------------------------------------------------
   8.a genSynthLevel (0..0x7fff) est calculé par setSynthLevel (sound_level_management.cpp) à partir des
       coders GLCODER (niveau, 0..255, décalé de 7 : 255 donne 0x7f80) et GLCODERATT (atténuateur d'une
       entrée de niveau qui n'existe pas encore). Ces 2 coders sont actifs dans tous les menus.

   8.b Une passe sur tout le tampon, après l'écho et la réverbération : chaque échantillon est multiplié
       par niveau / 32768, avec une rampe sur les 512 échantillons depuis le niveau de la fin du tampon
       précédent (pas de saut, pas de clic). Le niveau est toujours inférieur à 1 : pas de limiteur.

   8.c Gauche = droite : un seul produit par paire, recopié sur les 2 canaux (à revoir si le synthé
       devient stéréo).


   -----------------------------------------------------------------------------------------------------
   9. En amont : d'où viennent les amplitudes (sound_level_management.cpp)
   -----------------------------------------------------------------------------------------------------
   9.a Niveau d'une onde : coder 0..63 converti par la table waveLevel (69 dB en 62 pas) ; gain de la
       voice : coder 0..31, table amplLevel (pas de 3 dB).

   9.b Ces niveaux de coder glissent (2 passe-bas à 1 pôle de 16 ms en cascade, environ 50 ms de 10 % à
       90 %, ampGlideTick chaque ms) : un cran de coder ne fait pas de saut. La modulation (LFO, ADSR,
       entrées) s'ajoute après ce glissement et reste rapide.

   9.c setVoiceAmpl écrit la cible (newBasicWaveAmpl ou genAmpl) ; fillVoiceBuffer_mono la rejoint par
       ses rampes au tampon suivant (§ 3.e et § 5.b).
   ----------------------------------------------------------------------------------------------------- */

#endif // _FILLVOICES_H_

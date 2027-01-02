.. _five_bars_drawing:

###################################
Dessiner avec le système 5 barres
###################################

*******************************
Le nœud de dessin
*******************************

À quoi sert-il ?
================

Le nœud de contrôle (voir :ref:`five_bars_ros2_package`) place le stylo à une position.
Pour dessiner, il faut lui envoyer une suite de positions proches les unes des autres : c'est le rôle du nœud ROS2 ``five_bars_draw``.

Il lit les points d'un dessin dans un fichier YAML, vérifie que tout le dessin est réalisable, puis envoie les points un par un au nœud de contrôle.

Ce qui est attendu :

* **découper les longs segments** : le fichier ne donne que les sommets, le nœud ajoute des points entre eux ;
* **tout vérifier avant le départ** : si un seul point pose problème, rien n'est envoyé et le robot ne bouge pas ;
* **expliquer un refus** : le message donne la raison et, si possible, le point ou la ligne en cause ;
* **envoyer les points à intervalle régulier**, choisi par l'utilisateur.

**Pourquoi découper ?** Entre deux points, chaque moteur rejoint son angle de son côté : on ne maîtrise pas les positions intermédiaires du stylo, qui ne suit pas forcément une ligne droite.
Avec des points rapprochés, le stylo repasse souvent sur la ligne voulue. L'écart entre les points est choisi par l'utilisateur : plus il est petit, plus le tracé est fidèle, mais plus le dessin est long.

**Pourquoi tout vérifier avant ?** Sinon, le problème apparaîtrait en plein dessin.
Le nœud de contrôle refuserait le mauvais point, puis le stylo irait directement au suivant : le dessin serait raté, et le robot ferait un mouvement plus long que prévu, sans vérification.

Le stylo ne peut pas se lever : un dessin est donc **un seul trait continu**.

Décrire un dessin
=================

Un dessin est un fichier YAML qui contient une suite de points à parcourir dans l'ordre, à la manière d'un G-code, le langage des imprimantes 3D et des machines à commande numérique.

Le projet contient deux dessins par défaut, un carré et un cercle, dans ``five_bars_control/drawings``.
En ajouter un est très simple : il suffit d'écrire un nouveau fichier (voir :ref:`five_bars_drawing_create`). Voici celui du carré :

.. literalinclude:: ../../../../mujoco/five_bars_ws/src/five_bars_control/drawings/carre.yaml
   :language: yaml
   :caption: ``carre.yaml``

* ``points`` : positions ``[x, y]`` du stylo en **mètres**, dans l'ordre du tracé. Pour fermer la figure, le dernier point reprend le premier.
* ``max_spacing`` et ``interval`` : réglages facultatifs.

.. list-table:: Réglages du dessin
   :header-rows: 1
   :widths: 20 54 26

   * - Réglage
     - Rôle
     - Valeur par défaut
   * - ``max_spacing``
     - distance maximale entre deux points envoyés
     - 0,010 m
   * - ``interval``
     - temps entre deux points envoyés
     - 1 s

Un réglage peut être donné à trois endroits. Le nœud prend, dans l'ordre : la **ligne de commande**, sinon le **fichier du dessin**, sinon la **valeur par défaut**.

Comment fonctionne-t-il ?
=========================

.. list-table:: Trajet d'un dessin
   :header-rows: 1
   :widths: 6 24 42 28

   * - N°
     - Étape
     - Action
     - Exemple du carré
   * - 1
     - Lecture
     - lit le fichier et refuse ce qui est mal écrit
     - lit les 5 points
   * - 2
     - Découpage
     - ajoute des points dans les segments |br|
       plus longs que ``max_spacing``
     - découpe les 4 côtés de 30 mm |br|
       et obtient 13 points
   * - 3
     - Vérification
     - contrôle chaque point, |br|
       y compris les points ajoutés
     - accepte les 13 points
   * - 4
     - Attente
     - attend d'être relié au nœud de contrôle
     - attend ``five_bars_control``
   * - 5
     - Envoi
     - publie un point par intervalle |br|
       sur ``/five_bars/pen_target``, puis s'arrête
     - publie les 13 points en 13 s

Le code est séparé en trois parties, qui suivent ces étapes :

.. list-table:: Fichiers du nœud de dessin, dans ``five_bars_control``
   :header-rows: 1
   :widths: 34 66

   * - Fichier
     - Rôle
   * - ``src/drawing_reader.cpp``
     - étape 1 : classe ``DrawingReader``
   * - ``src/drawing_checker.cpp``
     - étapes 2 et 3 : classe ``DrawingChecker``
   * - ``src/draw_node.cpp``
     - étapes 4 et 5 : nœud ROS2, qui appelle les deux classes
   * - ``src/drawing.hpp``
     - déclarations communes aux trois fichiers
   * - ``launch/draw.launch.py``
     - démarre le nœud avec la géométrie, les limites et les réglages

Découpage
---------

Chaque segment est partagé en morceaux égaux, au plus longs de ``max_spacing`` :

.. literalinclude:: ../../../../mujoco/five_bars_ws/src/five_bars_control/src/drawing_checker.cpp
   :language: cpp
   :start-at: // Segment qui mène au point i
   :end-at: result.push_back(p);
   :dedent: 4
   :emphasize-lines: 6-7, 15-18

* ``pieces`` est le nombre de morceaux : 30 mm avec un espacement de 10 mm donnent 3 morceaux.
* ``refusal`` vérifie le point. S'il est refusé, ``throw`` arrête tout : aucun point n'a encore été envoyé.

Vérification
------------

Les trois premiers contrôles sont ceux du nœud de contrôle. Les deux nœuds appellent la même fonction, ``checkTarget``, du package ``five_bars_kinematics``.
Le quatrième est propre au dessin.

.. list-table:: Contrôles faits sur chaque point, dans cet ordre
   :header-rows: 1
   :widths: 26 46 28

   * - Raison du refus
     - Signification
     - Explication
   * - ``point inatteignable``
     - les barres ne peuvent pas atteindre le point
     - :ref:`five_bars_ros2_package`
   * - ``point hors limites``
     - un moteur devrait dépasser ses limites
     - :ref:`five_bars_tests_limits`
   * - ``collision entre les bras``
     - :math:`A_2` et :math:`A_4` seraient à moins de 35 mm
     - :ref:`five_bars_collision_test`
   * - ``MGI incohérent``
     - les angles du MGI, remis dans le MGD, |br|
       ne redonnent pas le point demandé
     - ci-dessous

**Pourquoi le quatrième contrôle ?** Pour certains points situés derrière les moteurs (y négatif), le MGI donne des angles qui correspondent à une autre position du stylo.
Par exemple, pour (120 ; -60) mm, le MGD appliqué aux angles trouvés donne (79,8 ; 202,6) mm, soit 266 mm plus loin.
Cette valeur est calculée avec les modèles, elle n'a pas été mesurée en simulation.
Le nœud de contrôle accepte ce point ; le nœud de dessin le refuse.

Envoi
-----

.. literalinclude:: ../../../../mujoco/five_bars_ws/src/five_bars_control/src/draw_node.cpp
   :language: cpp
   :start-at: // Dates absolues
   :end-at: publisher_->publish(msg);
   :dedent: 4
   :emphasize-lines: 4-5

L'heure de chaque envoi est calculée à partir du départ : le retard ne s'accumule donc pas d'un point à l'autre.

.. note::

   Le nœud n'attend pas que le stylo soit arrivé pour envoyer le point suivant.
   Un intervalle trop court ne laisse pas au robot le temps d'atteindre chaque point.
   C'est donc à l'utilisateur de choisir une valeur cohérente.

.. _five_bars_drawing_tests:

*********************
Tests du dessin
*********************

Démarche
========

Les tests ont été écrits avant le code, selon le précepte du TDD (cf. :ref:`five_bars_tests`).
Ils sont dans ``five_bars_control/test/test_draw_node.py``.

Chaque test lance le nœud avec un dessin, puis observe les points publiés, le message affiché et la façon dont le nœud se termine.
Ce qui est déjà testé ailleurs, comme le calcul des collisions, n'est pas testé à nouveau : on vérifie seulement que le dessin est bien refusé.

Dans cette partie, les positions et les longueurs sont en millimètres.

Liste des tests
===============

Lecture du fichier (5 tests)
----------------------------

.. list-table::
   :header-rows: 1
   :widths: 30 32 38

   * - Test
     - Ce que le code doit faire
     - Comment on le vérifie
   * - **Lecture des dessins** |br|
       ``test_square_and_circle_are_read``
     - Lire le carré et le cercle |br|
       sans modifier les points.
     - Les points publiés sont les points attendus, |br|
       dans le même ordre, à 10\ :sup:`-12` m près. |br|
       Espacement de 1 m : rien n'est découpé.
   * - **Fichier absent** |br|
       ``test_missing_file_is_refused``
     - Refuser le dessin |br|
       et dire « introuvable ».
     - On donne un chemin qui n'existe pas. |br|
       Aucun point ne doit être publié.
   * - **Syntaxe** |br|
       ``test_syntax_error_is_reported_with_its_line``
     - Refuser un fichier YAML mal écrit |br|
       et donner la ligne de l'erreur.
     - 3 fichiers : crochet manquant, accolade |br|
       manquante, crochet en trop.
   * - **Structure** |br|
       ``test_wrong_structure_is_refused``
     - Refuser un fichier sans liste |br|
       de points utilisable.
     - 4 fichiers : vide, sans ``points``, |br|
       ``points`` vide, ``points`` qui n'est pas une liste.
   * - **Point mal écrit** |br|
       ``test_badly_written_point_is_refused_with_its_number``
     - Refuser le dessin et donner |br|
       le numéro du point.
     - Le 2\ :sup:`e` point est remplacé par 8 erreurs : |br|
       1 ou 3 valeurs, texte, valeur ou point vide, |br|
       ``nan``, ``inf``, virgule décimale. |br|
       Le message doit contenir « point 2 ».

Découpage (4 tests)
-------------------

.. list-table::
   :header-rows: 1
   :widths: 30 32 38

   * - Test
     - Ce que le code doit faire
     - Comment on le vérifie
   * - **Ligne droite** |br|
       ``test_long_segments_are_split``
     - Découper les segments |br|
       de plus de 10 mm.
     - 3 lignes : horizontale (45 mm), verticale |br|
       (36 mm) et oblique (50 mm). Chaque point |br|
       est sur le segment à 10\ :sup:`-9` m près, à 10 mm |br|
       au plus du précédent et plus près de l'arrivée |br|
       que lui : le stylo ne revient pas en arrière.
   * - **Espacement modifiable** |br|
       ``test_spacing_parameter_is_used``
     - Respecter l'espacement demandé.
     - Même contrôle sur la ligne oblique avec |br|
       5, 2 et 20 mm. On vérifie aussi qu'il y a |br|
       le bon nombre de points, +1 en cas |br|
       d'arrondi.
   * - **Segments courts** |br|
       ``test_short_segments_are_not_split``
     - Ne rien ajouter si les points |br|
       sont déjà assez proches.
     - Un segment de 8 mm et le cercle, dont les |br|
       segments font 2,6 mm : les points publiés |br|
       sont exactement ceux du dessin.
   * - **Espacement invalide** |br|
       ``test_bad_spacing_is_refused``
     - Refuser un espacement |br|
       nul ou négatif.
     - Espacements de 0 et -10 mm.

Le nœud lui-même ne limite pas le nombre de points. C'est le test qui le contrôle : un code qui découperait toujours tous les 1 mm respecterait l'écart maximal que le test vérifie mais ignorerait le réglage de l'utilisateur.

Dessin invalide (5 tests)
-------------------------

Si un seul point est incorrect, tout le dessin est refusé. Dès le premier point incorrect, il :

#. affiche ``Dessin invalide``, la raison et la position du point ;
#. ne publie **aucun point**, même ceux qui sont corrects : le robot ne bouge pas ;
#. s'arrête avec un code d'erreur.

L'utilisateur corrige alors son fichier et relance le dessin. Chaque test ci-dessous vérifie la raison affichée, l'absence de point publié et le code d'erreur.

Pour les quatre premiers tests, le mauvais point est placé après un carré correct.
Un code qui enverrait les points avant d'avoir tout vérifié serait ainsi repéré.

.. list-table::
   :header-rows: 1
   :widths: 30 32 38

   * - Test
     - Ce que le code doit faire
     - Comment on le vérifie
   * - **Inatteignable** |br|
       ``test_unreachable_point_is_refused``
     - Refuser tout le dessin |br|
       et dire « inatteignable ».
     - Carré, puis (500 ; 500).
   * - **Hors limites** |br|
       ``test_point_outside_joint_limits_is_refused``
     - Refuser tout le dessin |br|
       et dire « hors limites ».
     - Carré, puis (18 ; 80).
   * - **Collision** |br|
       ``test_point_causing_collision_is_refused``
     - Refuser tout le dessin |br|
       et dire « collision ».
     - Carré, puis (110 ; -80).
   * - **MGI incohérent** |br|
       ``test_point_with_incoherent_inverse_model_is_refused``
     - Refuser tout le dessin |br|
       et dire « incohérent ».
     - Carré, puis (120 ; -60).
   * - **Erreur au milieu d'un segment** |br|
       ``test_error_in_the_middle_of_a_segment_is_refused``
     - Vérifier aussi les points |br|
       ajoutés par le découpage.
     - Segment de (70 ; 110) à (110 ; 150) : |br|
       les deux extrémités sont permises, |br|
       le milieu est hors limites.

Envoi (2 tests)
---------------

.. list-table::
   :header-rows: 1
   :widths: 30 32 38

   * - Test
     - Ce que le code doit faire
     - Comment on le vérifie
   * - **Dessin valide** |br|
       ``test_valid_drawing_is_sent_at_regular_interval``
     - Envoyer tous les points |br|
       à intervalle régulier, |br|
       puis se terminer.
     - Carré envoyé au vrai nœud de contrôle, toutes |br|
       les 1 s puis toutes les 0,2 s. Tous les points |br|
       sont reçus, aucun n'est refusé, et chaque |br|
       intervalle est juste à ± 20 ms.
   * - **Intervalle invalide** |br|
       ``test_bad_interval_is_refused``
     - Refuser un intervalle |br|
       nul ou négatif.
     - Intervalles de 0 et -1 s.

Réglages écrits dans le fichier (3 tests)
-----------------------------------------

.. list-table::
   :header-rows: 1
   :widths: 30 32 38

   * - Test
     - Ce que le code doit faire
     - Comment on le vérifie
   * - **Réglages du fichier** |br|
       ``test_settings_from_the_file_are_applied``
     - Utiliser les réglages écrits |br|
       dans le fichier du dessin.
     - Ligne de 50 mm, avec 5 mm et 0,2 s dans |br|
       le fichier et rien dans la commande.
   * - **Priorité de la commande** |br|
       ``test_command_line_overrides_the_file``
     - Préférer la ligne de commande |br|
       au fichier.
     - Même fichier, mais 20 mm et 0,1 s dans la |br|
       commande : 5 points au plus sont publiés, |br|
       contre 11 au moins avec les 5 mm du fichier.
   * - **Réglage invalide** |br|
       ``test_bad_setting_in_the_file_is_refused``
     - Refuser le dessin |br|
       et nommer le réglage.
     - ``max_spacing`` : texte et 0. |br|
       ``interval`` : texte et -1.

Choix des valeurs
=================

.. list-table:: Origine des valeurs utilisées
   :header-rows: 1
   :widths: 38 62

   * - Valeur
     - Origine
   * - Lecture des points : 10\ :sup:`-12` m
     - seuil déjà utilisé pour comparer le C++ et le Python |br|
       (voir :ref:`five_bars_tests`, « Simulation comme référence »)
   * - MGI incohérent : 0,1 mm
     - tolérance déjà utilisée pour la position du stylo |br|
       (même tableau)
   * - Points (500 ; 500) et (18 ; 80)
     - déjà utilisés pour tester le nœud de contrôle |br|
       (voir :ref:`five_bars_tests`, « Liste des tests »)
   * - Points (110 ; -80) et (120 ; -60)
     - déjà utilisés pour tester la collision |br|
       (voir :ref:`five_bars_collision_test`, « Positions testées »)
   * - Espacement de 10 mm, intervalle de 1 s
     - arbitraires et **modifiables par l'utilisateur**
   * - Espacements de 2, 5 et 20 mm, |br|
       intervalles de 0,1 et 0,2 s
     - arbitraires : valeurs différentes de celles par défaut ; |br|
       les intervalles courts accélèrent aussi les tests
   * - Précision de l'intervalle : ± 20 ms
     - arbitraire
   * - Durée totale à la réception : ± 0,2 s
     - arbitraire : vérifie que l'heure d'envoi écrite |br|
       par le nœud est vraie
   * - Points sur le segment : 10\ :sup:`-9` m
     - arbitraire : ne laisse passer que les arrondis
   * - Carré de 30 mm, cercle de 15 mm de rayon, |br|
       lignes de 36, 45 et 50 mm
     - arbitraires, choisis dans la zone de dessin |br|
       (x de 20 à 80 mm, y de 130 à 170 mm)

Des tests au code, étape par étape
==================================

Le code a été écrit morceau par morceau, en relançant les tests à chaque fois.
La dernière colonne donne les tests qui **échouent tant que les fichiers de l'étape n'existent pas**.

.. list-table:: Avancement du code et tests réussis
   :header-rows: 1
   :widths: 6 40 14 40

   * - N°
     - Fichiers écrits
     - Réussis
     - Nouveaux tests réussis
   * - 1
     - ``test_draw_node.py`` |br|
       ``carre.yaml``, ``cercle.yaml``
     - 0 sur 16
     - aucun : le nœud n'existe pas
   * - 2
     - ``drawing.hpp`` |br|
       ``drawing_reader.cpp`` |br|
       ``draw_node.cpp``, réduit à la lecture
     - 4 sur 16
     - Fichier absent, Syntaxe, Structure, |br|
       Point mal écrit
   * - 3
     - ``drawing_checker.cpp``
     - 10 sur 16
     - Espacement invalide, Inatteignable, |br|
       Hors limites, Collision, MGI incohérent, |br|
       Erreur au milieu d'un segment
   * - 4
     - ``checkTarget``, mis en commun |br|
       dans ``kinematics.cpp``
     - 10 sur 16
     - aucun : le code est réorganisé, |br|
       son résultat ne change pas
   * - 5
     - ``test_draw_node.py``, avec **3 tests de plus** |br|
       ``drawing_reader.cpp``, avec la lecture |br|
       des réglages
     - 12 sur 19
     - Intervalle invalide, Réglage invalide
   * - 6
     - ``draw_node.cpp``, avec l'envoi |br|
       ``draw.launch.py``
     - 18 sur 19
     - Lecture des dessins, Ligne droite, |br|
       Espacement modifiable, Segments courts, |br|
       Réglages du fichier, Priorité de la commande. |br|
       Dessin valide réussit **parfois**
   * - 7
     - ``draw_node.cpp``, avec l'attente |br|
       du nœud de contrôle |br|
       ``test_draw_node.py``, avec le test |br|
       « Dessin valide » **modifié**
     - 19 sur 19
     - Dessin valide, à chaque fois

* **Étape 5 :** on passe de 16 à 19 tests, car une fonction a été ajoutée en cours de route. Au départ, l'espacement et l'intervalle se donnaient seulement dans la commande. Pour pouvoir aussi les écrire dans le fichier du dessin, 3 tests ont d'abord été ajoutés, puis le code.
* **Étapes 6 et 7 :** « Dessin valide » ne réussissait pas à chaque lancement. Le code et le test ont été modifiés, comme expliqué ci-dessous.

Un test qui échoue une fois sur deux
====================================

**Observation.** À l'étape 6, « Dessin valide » a échoué dans 3 lancements complets sur 6. Lancé seul, il réussissait 10 fois sur 10.

**Cause.** Le premier point reçu n'était pas le premier du carré. Le nœud commençait dès qu'il était relié à un abonné, or ce test en a deux : le nœud de contrôle et le test lui-même. Le second, relié plus tard, ratait le début.

**Correction.** Le nœud attend maintenant des abonnés **par leur nom**, donnés par le paramètre ``wait_for`` (``five_bars_control`` par défaut).
Le test a aussi été modifié : il demande au nœud d'attendre les deux abonnés, et mesure l'intervalle avec l'heure d'**envoi**, écrite dans chaque message, pour ne pas compter son propre retard.

**Analyse.** Le test avait raison d'échouer : le défaut était dans le code mais le test était tout de même défaillant. Si le test avait été correctement écrit dès le départ, nous aurions eu un échec à chaque lancement. L'erreur pouvait aussi arriver en vrai, par exemple avec un ``ros2 topic echo`` ouvert : le robot aurait commencé le dessin au milieu. Nous avons donc eu de la chance de détecter ce problème à cette étape du processus de développement. Cela souligne bien l'importance de définir très précisément ses tests, dès le départ.

.. _five_bars_drawing_usage:

***********************
Comment l'utiliser ?
***********************

En simulation
=============

**1. Lancer la simulation** et le nœud de contrôle. Dans un premier terminal, depuis la racine du dépôt :

.. code-block:: bash

   cd mujoco/five_bars_ws
   docker/start.sh ros2 launch five_bars_bringup control_sim.launch.py

**2. Ouvrir un second terminal dans le conteneur**, une fois la simulation affichée, depuis la racine du dépôt :

.. code-block:: bash

   cd mujoco/five_bars_ws
   docker/start.sh

**3. Lancer le dessin**, dans ce second terminal. Sans réglage, c'est le carré qui est dessiné :

.. code-block:: bash

   ros2 launch five_bars_control draw.launch.py

Pour choisir un autre dessin, donner le chemin du fichier :

.. code-block:: bash

   ros2 launch five_bars_control draw.launch.py drawing:=/ws/src/five_bars_control/drawings/cercle.yaml

Pour changer les réglages sans modifier le fichier, les ajouter à la commande, ici avec le carré :

.. code-block:: bash

   ros2 launch five_bars_control draw.launch.py max_spacing:=0.005 interval:=0.5

Avec les réglages des fichiers, le carré (13 points) prend environ 13 s et le cercle (37 points) environ 37 s.
Le stylo avance par à-coups, un point à la fois.

.. note::

   Si ROS2 répond ``Package 'five_bars_control' not found``, le second terminal a été ouvert avant la fin de la compilation.
   Le recharger avec ``source /ws/install/setup.bash``, puis relancer la commande.

.. admonition:: À compléter

   * capture du cercle dessiné en simulation

.. _five_bars_drawing_create:

Créer son propre dessin
=======================

#. Créer un fichier ``.yaml`` dans ``mujoco/five_bars_ws/src/five_bars_control/drawings``, sur le modèle de ``carre.yaml``. (Les points sont en mètres, avec un point comme séparateur décimal)
#. Rester de préférence dans la zone de dessin : x de 0,02 à 0,08 m et y de 0,13 à 0,17 m.
#. Lancer le dessin avec ``drawing:=/ws/src/five_bars_control/drawings/<nom_du_fichier>.yaml``.

Pour le conteneur, le dossier ``/ws/src`` est celui de l'ordinateur : il n'y a rien à compiler.

Comprendre la réponse
=====================

.. list-table:: Messages du nœud de dessin
   :header-rows: 1
   :widths: 48 52

   * - Message
     - Signification
   * - ``Dessin valide : 13 points, un toutes les 1.00 s``
     - tous les points sont acceptés
   * - ``En attente du nœud de contrôle...``
     - si ce message reste le dernier, le nœud de contrôle |br|
       n'est pas lancé : voir l'étape 1
   * - ``Dessin terminé``
     - tous les points ont été envoyés
   * - ``Dessin invalide : ...``
     - rien n'a été envoyé ; la raison suit

Par exemple, pour un segment dont le milieu sort des limites :

.. code-block:: text

   Dessin invalide : point hors limites : (76.7 ; 116.7) mm, entre les points 1 et 2 du fichier

Lancer les tests
================

Depuis la racine du dépôt, sans conteneur déjà ouvert :

.. code-block:: bash

   cd mujoco/five_bars_ws
   docker/start.sh bash -c "colcon test --packages-select five_bars_control; colcon test-result --verbose"

Pour lancer **un seul test**, dans un terminal du conteneur (voir :ref:`five_bars_tests_shell`), indiquer d'abord où se trouvent les deux nœuds, une fois par terminal :

.. code-block:: bash

   export FIVE_BARS_DRAW_NODE=build/five_bars_control/five_bars_draw_node
   export FIVE_BARS_CONTROL_NODE=build/five_bars_control/five_bars_control_node

.. code-block:: bash

   python3 src/five_bars_control/test/test_draw_node.py TestDrawNode.<nom_du_test>

Ces tests utilisent un réseau ROS2 séparé (``ROS_DOMAIN_ID`` 88), pour ne pas commander un robot ou une simulation déjà en marche.

Sur le robot réel
=================

.. warning::

   Le dessin n'a **pas encore été essayé sur le robot réel**. Le pilote qui transmet les angles aux moteurs n'existe pas encore dans le dépôt (voir :ref:`five_bars_real_tests`).

Le nœud de dessin ne dépend pas de la simulation : il envoie des positions au nœud de contrôle, qui calcule les angles.
Une fois le pilote des moteurs lancé à la place de la simulation, les commandes prévues sont les suivantes, chacune dans son terminal :

.. code-block:: bash

   ros2 launch five_bars_control control.launch.py

.. code-block:: bash

   ros2 launch five_bars_control draw.launch.py drawing:=<chemin_du_dessin> interval:=2.0

Avant le premier dessin :

* suivre les précautions de la page :ref:`five_bars_real_tests` ;
* lancer le même dessin en simulation ;
* commencer avec un grand intervalle, puis le réduire : 2 s est une valeur de départ arbitraire ;
* placer le stylo près du premier point, car le trajet jusqu'à ce point n'est pas vérifié.

*********
Limites
*********

* **Pas de retour :** le nœud ne sait pas si le stylo a atteint le point. Un moteur bloqué n'est pas détecté.
* **Trajet entre deux points :** seuls les points envoyés sont vérifiés, pas le trajet jusqu'au premier point puis les trajets entre eux. Réduire ``max_spacing`` rapproche le tracé de la ligne voulue et réduit la probabilité qu'un problème apparaissent entre deux points.
* **Vitesse des moteurs :** elle n'est ni contrôlée ni vérifiée. Le rythme dépend seulement de ``max_spacing`` et de ``interval``. C'est donc à l'utilisateur de choisir sagement ces valeurs.

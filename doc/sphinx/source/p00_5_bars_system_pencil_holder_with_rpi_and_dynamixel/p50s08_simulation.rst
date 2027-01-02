.. _five_bars_simulation:

################################
Simulation du système 5 barres
################################

********************
Code de simulation
********************

.. admonition:: À compléter par Félicien (étape 8)

   * modèle utilisé et traitement de la chaîne fermée
   * commande de lancement

.. _five_bars_simulation_tests:

****************************
Essais avec Gazebo et RViz
****************************

.. admonition:: À compléter par Félicien (étape 9)

   * scénarios testés et captures d'écran
   * critères à remplir avant de passer aux essais réels
.. _five_bars_simulation_gazebo:

*********************************************
Et avec Gazebo ? Ce qu'il aurait fallu faire
*********************************************

La consigne prévoit des essais avec Gazebo et RViz. Nous avons décidé de garder RViz et de remplacer Gazebo par MuJoCo. Veuillez trouver les justifications ci-dessous.

.. note::

   Cette partie est une étude théorique faite à partir de la documentation. Aucun essai n'a été réalisé avec Gazebo.

Pourquoi ce choix ?
===================

* **Même rôle.** Les deux outils simulent la physique du robot. RViz, lui, affiche seulement le robot.
* **Déjà utilisé.** Une simulation MuJoCo est fournie avec le projet et sert de référence aux tests (voir :ref:`five_bars_tests`).
* **Chaîne fermée.** MuJoCo relie directement les deux avant-bras en :math:`A_3`. Gazebo Sim n'accepte pas qu'un corps ait deux parents : il faut contourner le problème.
* **Peu de vérifications en plus.** Gazebo lirait les mêmes longueurs, dans ``geometry.yaml``. Une longueur fausse resterait donc invisible. Le gain serait de comparer deux moteurs physiques différents.

Travail à prévoir
=================

.. list-table:: Étapes pour ajouter Gazebo au projet
   :header-rows: 1
   :widths: 6 28 66

   * - N°
     - Étape
     - Contenu
   * - 1
     - Installer Gazebo
     - Ajouter au ``Dockerfile`` les paquets ``ros-jazzy-ros-gz`` et |br|
       ``ros-jazzy-gz-ros2-control``. La version associée à ROS2 Jazzy |br|
       est Gazebo Harmonic.
   * - 2
     - Compléter l'URDF
     - Donner une masse au bâti et le fixer au sol : l'URDF actuel |br|
       n'a ni l'un ni l'autre.
   * - 3
     - Fermer la chaîne en :math:`A_3`
     - Garder la chaîne ouverte de l'URDF, puis la fermer au démarrage |br|
       avec le plugin ``DetachableJoint``. Il crée une liaison fixe : |br|
       il faudrait donc ajouter une petite pièce qui pivote en :math:`A_3`. |br|
       Le robot doit démarrer dans une position où les deux |br|
       avant-bras se touchent déjà, par exemple celle de repos.
   * - 4
     - Relier les moteurs
     - Dans l'URDF, remplacer ``five_bars_hardware/MujocoTopicSystem`` |br|
       par ``gz_ros2_control/GazeboSimSystem`` et ajouter le plugin |br|
       Gazebo qui lance ``ros2_control``. Le nœud de contrôle |br|
       ne change pas.
   * - 5
     - Régler les moteurs
     - Choisir ``position_proportional_gain``. Avec la valeur par défaut (0,1) |br|
       et la fréquence du projet (100 Hz), le temps de réponse est de 0,1 s : |br|
       l'intervalle d'envoi de 1 s convient, mais pas un intervalle de 0,1 s.
   * - 6
     - Lire la position du stylo
     - Publier la position simulée du stylo dans ROS2 avec |br|
       ``ros_gz_bridge``, sur le modèle de ``/five_bars/sim/pen_position``.
   * - 7
     - Utiliser une seule horloge
     - Si la simulation est plus lente que le temps réel, les points |br|
       partent trop tôt. Il faudrait activer ``use_sim_time`` et modifier |br|
       le nœud de dessin, qui compte aujourd'hui en temps réel.


Tests à écrire
==============

Comme pour MuJoCo, il faudrait d'abord tester la simulation elle-même, puis s'en servir pour tester le reste.
Les tests seraient lancés sans affichage, pour fonctionner aussi sur GitHub.

Seuls trois tests seraient nouveaux :

.. list-table:: Tests propres à Gazebo, dans l'ordre
   :header-rows: 1
   :widths: 25 43 32

   * - Test
     - Méthode
     - Critère
   * - **1. Chaîne fermée**
     - Mesurer la distance entre les deux côtés de :math:`A_3`, |br|
       au repos puis pendant un mouvement.
     - Écart maximal à fixer |br|
       après une première mesure
   * - **2. Gazebo et MuJoCo**
     - Envoyer les mêmes angles aux deux simulations et comparer |br|
       la position du stylo : au repos, pour les 16 configurations |br|
       déjà utilisées et pour une consigne hors limites.
     - 0,1 mm
   * - **3. Dessin complet**
     - Dessiner le carré et le cercle avec les vrais nœuds. |br|
       Mesurer l'écart à chaque point, juste avant l'envoi |br|
       du suivant.
     - 0,5 mm

* **Le test 1 est le plus important** : dans Gazebo, la fermeture est ajoutée par un plugin. Si elle ne fonctionne pas, les avant-bras se séparent et les tests suivants ne prouvent rien.
* **Le test 2** évite de refaire les tests existants. La position de repos, les moteurs, les limites et les modèles géométriques sont déjà vérifiés avec MuJoCo (voir :ref:`five_bars_tests`) : si les deux simulations sont d'accord, ces résultats restent valables avec Gazebo.
* **Le test 3** vérifie la liaison entre ``ros2_control`` et Gazebo, qui est différente de celle de MuJoCo.

Les 16 configurations et les écarts de 0,1 et 0,5 mm sont ceux des tests existants.

Sources
=======

* `gz_ros2_control pour ROS2 Jazzy <https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html>`_ : installation, URDF, gain et temps de réponse.
* `gz_attach_links <https://github.com/oKermorgant/gz_attach_links>`_ : chaînes fermées dans Gazebo Sim, avec un exemple de robot 5 barres.
* `DetachableJoint <https://gazebosim.org/api/sim/8/detachablejoints.html>`_ : plugin qui attache deux corps pendant la simulation.
* `ros_gz <https://github.com/gazebosim/ros_gz>`_ : liaison entre ROS2 et Gazebo.

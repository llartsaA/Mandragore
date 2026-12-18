# Organisation du dépôt
```
Mandragore/              projet complet
├── Core/Src/main.c      tout le code de la serre
├── Core/Inc/main.h      noms des broches (généré par CubeMX)
├── Core/Src/*.c         init des périphériques (généré par CubeMX)
├── Drivers/             bibliothèques nécessaires
└── Mandragore.ioc       configuration CubeMX (broches, timers, ADC... générateur du code de fonctionnement de base qui est en dehors de /* USER CODE BEGIN XXX */ et /* USER CODE END XXX */)

tests/                   petits programmes de test de chaque composant
├── boutons/
├── capteur_humidite/
├── capteur_temperature/
├── carte_moteur/
└── ecran_lcd/
```

# Explication des fonctions

## Constantes
  Tous les réglages au même endroit : étalonnage des capteurs, seuils de température et d'humidité, durées de la pompe, antirebond, PWM.

## Variables
  Mode courant, état voulu des actionneurs, état de l'arrosage, dernières mesures, et deux tampons de texte (série et LCD).

## Capteurs
	ADC_Lire_mV          : lit un canal de l'ADC (moyenne de 8 mesures) en mV.
 	Temperature_dixiemes : convertit la tension du TMP235 en dixièmes de °C.
  	Humidite_pourcent    : convertit la tension de la sonde en % (0 à 100).
  	Mesurer              : lit les deux capteurs et vérifie que les valeurs sont plausibles.

## Actionneurs
  	PWM_Regler            : règle une sortie PWM (utilisée en tout ou rien).
  	Actionneurs_Appliquer : envoie l'état voulu sur les sorties (chauffage en pause quand la pompe tourne en AUTO).
  	Tout_Couper           : éteint tout et réinitialise l'arrosage.

## Boutons
  	Bouton_Appui : détecte un appui avec antirebond (30 ms), une seule fois par appui.

## Modes
  	Mode_Basculer    : passe de AUTO à MANUEL (BTN3), coupe tous les actionneurs.
  	Auto_Temperature : chauffage sous 20 °C, ventilateur au-dessus de 25 °C, avec hystérésis de 0,5 °C. Tout est coupé si le capteur est invalide.
  	Auto_Arrosage    : machine à états. Pompe 3 s si humidité < 20 %, 1 s si < 50 %, puis attente de 15 s avant de mesurer à nouveau.
  	Manuel_Gerer     : chaque bouton allume/éteint son actionneur. La pompe se coupe seule après 10 s.

## Affichage
  	Afficher     : envoie les mesures et états sur le terminal série et sur le LCD.
  	UART_Envoyer : envoie un texte sur la liaison série.

## LCD (HD44780)
  	LCD_Quartet  : envoie 4 bits + impulsion sur Enable.
  	LCD_Envoyer  : envoie un octet (commande ou caractère) en deux quartets.
  	LCD_Commande : envoie une commande, avec pause pour les commandes lentes.
 	LCD_Init     : séquence d'initialisation de l'écran.
  	LCD_Ecrire   : écrit une ligne de 16 caractères (complétée par des espaces).

## main()
  	Initialisation : ADC, PWM, LCD, messages de démarrage
 	Boucle infinie :
   		1. lire les boutons
    		2. BTN3 : changer de mode
    		3. toutes les 500 ms : mesurer, réguler la température (AUTO), afficher
    		4. exécuter le mode courant (arrosage en AUTO, boutons en MANUEL)
    		5. appliquer l'état voulu sur les sorties

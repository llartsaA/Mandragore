/* USER CODE BEGIN Header */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct
{
  GPIO_TypeDef *port;
  uint16_t      pin;
  uint8_t       etat_stable;   /* 1 = appuyé (après anti-rebond) */
  uint8_t       dernier_brut;  /* dernière lecture brute          */
  uint32_t      t_changement;  /* instant du dernier changement   */
} Bouton_t;

/* Mode de fonctionnement de la serre */
typedef enum
{
  MODE_AUTO = 0,   /* régulation automatique selon les seuils */
  MODE_MANUEL      /* l'utilisateur pilote avec les boutons   */
} Mode_t;

/* Étapes de l'arrosage automatique */
typedef enum
{
  ARROSAGE_VERIF = 0,  /* on regarde si la terre est trop sèche         */
  ARROSAGE_POMPE,      /* la pompe tourne pendant duree_pompe           */
  ARROSAGE_ATTENTE     /* on laisse l'eau diffuser avant de re-mesurer  */
} EtatArrosage_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* ---------- Mesures ---------- */
#define VREF_MV             3300U  /* référence ADC = 3,3 V sur le Nucleo          */
#define ADC_MAX             4095U  /* ADC 12 bits                                  */
#define NB_MOYENNE          8U     /* nombre de mesures moyennées                  */
#define TMP235_OFFSET_MV    500    /* TMP235 : 500 mV à 0 °C, pente 10 mV/°C       */
#define HUM_SEC_MV          2000   /* A CALIBRER : sonde à l'air libre (sec)       */
#define HUM_EAU_MV          1000   /* A CALIBRER : sonde dans un verre d'eau       */
#define TEMP_MV_MIN         100U   /* < 100 mV (-40 °C) : capteur temp. en défaut  */
#define TEMP_MV_MAX         2000U  /* > 2000 mV (150 °C) : capteur temp. en défaut */
#define HUM_MV_MIN          200U   /* < 200 mV : capteur humidité débranché        */

/* ---------- Seuils du mode AUTO (modifiables) ---------- */
/* Températures en dixièmes de °C : 200 = 20,0 °C */
#define TEMP_MIN_DIX        200    /* en dessous : chauffage ON                    */
#define TEMP_MAX_DIX        250    /* au dessus  : ventilateur ON                  */
#define HYST_TEMP_DIX       5      /* hystérésis 0,5 °C (évite les ON/OFF rapides) */

#define HUM_TRES_SEC        20     /* humidité < 20 % : arrosage long              */
#define HUM_SEC             50     /* humidité < 50 % : arrosage court             */
#define POMPE_LONG_MS       3000U  /* durée de pompe si très sec                   */
#define POMPE_COURT_MS      1000U  /* durée de pompe si sec                        */
#define ATTENTE_ARROSAGE_MS 15000U /* attente avant de re-vérifier l'humidité      */

/* ---------- Sécurité mode MANUEL ---------- */
#define POMPE_MANU_MAX_MS   10000U /* la pompe se coupe seule après 10 s           */

/* ---------- Boutons ---------- */
#define NB_BOUTONS          4U
#define BTN_VENTILO         0U     /* BTN1 (D7)  : ventilateur en manuel  */
#define BTN_POMPE           1U     /* BTN2 (D10) : pompe en manuel        */
#define BTN_MODE            2U     /* BTN3 (A7)  : bascule AUTO / MANUEL  */
#define BTN_CHAUFFAGE       3U     /* BTN4 (D12) : chauffage en manuel    */

/* ---------- Divers ---------- */
#define PWM_PAS             1000U  /* Counter Period (999) + 1                     */
#define ANTIREBOND_MS       30U
#define PERIODE_MESURE_MS   500U   /* mesure + affichage toutes les 500 ms         */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static Bouton_t boutons[NB_BOUTONS] =
{
  { BTN1_GPIO_Port, BTN1_Pin, 0, 0, 0 },   /* BTN1 : ventilateur       */
  { BTN2_GPIO_Port, BTN2_Pin, 0, 0, 0 },   /* BTN2 : pompe             */
  { BTN3_GPIO_Port, BTN3_Pin, 0, 0, 0 },   /* BTN3 : mode AUTO/MANUEL  */
  { BTN4_GPIO_Port, BTN4_Pin, 0, 0, 0 },   /* BTN4 : chauffage         */
};

/* Mode et état voulu des actionneurs (1 = allumé) */
static Mode_t         mode          = MODE_AUTO;   /* AUTO par défaut */
static uint8_t        ventilo_on    = 0;
static uint8_t        pompe_on      = 0;
static uint8_t        chauffage_on  = 0;

/* Arrosage automatique */
static EtatArrosage_t etat_arrosage = ARROSAGE_VERIF;
static uint32_t       t_arrosage    = 0;   /* début de l'étape en cours      */
static uint32_t       duree_pompe   = 0;   /* durée de pompe choisie (ms)    */
static uint32_t       t_pompe_manu  = 0;   /* allumage de la pompe en manuel */

/* Dernières mesures */
static uint32_t       t_mesure      = 0;
static uint16_t       mv_temp       = 0;
static uint16_t       mv_hum        = 0;
static int32_t        temp_dix      = 0;   /* température en dixièmes de °C  */
static uint8_t        hum_pct       = 0;   /* humidité en %                  */
static uint8_t        temp_valide   = 0;
static uint8_t        hum_valide    = 0;
static uint8_t        mesure_ok     = 0;   /* 1 dès la première mesure       */

static char           tampon[128];
static char           ligne[17];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void     UART_Envoyer(const char *txt);
static uint16_t ADC_Lire_mV(uint32_t canal);
static int32_t  Temperature_dixiemes(uint16_t mv);
static uint8_t  Humidite_pourcent(uint16_t mv);
static void     Mesurer(void);
static void     PWM_Regler(uint32_t canal, uint8_t pourcent);
static void     Actionneurs_Appliquer(void);
static void     Tout_Couper(void);
static uint8_t  Bouton_Appui(Bouton_t *b);
static void     Mode_Basculer(void);
static void     Auto_Temperature(void);
static void     Auto_Arrosage(void);
static void     Manuel_Gerer(const uint8_t appui[]);
static void     Afficher(void);
static void     delai_us(uint32_t us);
static void     LCD_Quartet(uint8_t q);
static void     LCD_Envoyer(uint8_t octet, uint8_t rs);
static void     LCD_Commande(uint8_t cmd);
static void     LCD_Init(void);
static void     LCD_Ecrire(uint8_t ligne_lcd, const char *txt);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* ================= UART ================= */
static void UART_Envoyer(const char *txt)
{
  HAL_UART_Transmit(&huart2, (uint8_t *)txt, (uint16_t)strlen(txt), 100);
}

/* ================= CAPTEURS (ADC) ================= */
/* Lit un canal (ADC_CHANNEL_4 ou ADC_CHANNEL_5), moyenne NB_MOYENNE mesures, renvoie des mV */
static uint16_t ADC_Lire_mV(uint32_t canal)
{
  ADC_ChannelConfTypeDef cfg = {0};
  uint32_t somme = 0;
  uint32_t i;

  cfg.Channel      = canal;
  cfg.Rank         = ADC_REGULAR_RANK_1;
  cfg.SamplingTime = ADC_SAMPLINGTIME_COMMON_1;
  HAL_ADC_ConfigChannel(&hadc1, &cfg);

  for (i = 0; i < NB_MOYENNE; i++)
  {
    HAL_ADC_Start(&hadc1);
    if (HAL_ADC_PollForConversion(&hadc1, 10) == HAL_OK)
    {
      somme += HAL_ADC_GetValue(&hadc1);
    }
    HAL_ADC_Stop(&hadc1);
  }
  return (uint16_t)(((somme / NB_MOYENNE) * VREF_MV) / ADC_MAX);
}

/* TMP235 : 1 mV = 0,1 °C -> renvoie la température en dixièmes de °C */
static int32_t Temperature_dixiemes(uint16_t mv)
{
  return (int32_t)mv - TMP235_OFFSET_MV;
}

/* Capteur capacitif : plus c'est humide, plus la tension baisse */
static uint8_t Humidite_pourcent(uint16_t mv)
{
  int32_t p = ((int32_t)HUM_SEC_MV - (int32_t)mv) * 100 / (HUM_SEC_MV - HUM_EAU_MV);
  if (p < 0)   { p = 0; }
  if (p > 100) { p = 100; }
  return (uint8_t)p;
}

/* Mesure les 2 capteurs et vérifie que les valeurs sont plausibles */
static void Mesurer(void)
{
  mv_temp     = ADC_Lire_mV(ADC_CHANNEL_4);   /* A2 : TMP235   */
  mv_hum      = ADC_Lire_mV(ADC_CHANNEL_5);   /* A3 : humidité */
  temp_dix    = Temperature_dixiemes(mv_temp);
  hum_pct     = Humidite_pourcent(mv_hum);
  temp_valide = ((mv_temp >= TEMP_MV_MIN) && (mv_temp <= TEMP_MV_MAX)) ? 1U : 0U;
  hum_valide  = (mv_hum >= HUM_MV_MIN) ? 1U : 0U;
  mesure_ok   = 1U;
}

/* ================= ACTIONNEURS ================= */
static void PWM_Regler(uint32_t canal, uint8_t pourcent)
{
  __HAL_TIM_SET_COMPARE(&htim3, canal, ((uint32_t)pourcent * PWM_PAS) / 100U);
}

/* Recopie l'état voulu (ventilo_on, pompe_on, chauffage_on) sur les sorties */
static void Actionneurs_Appliquer(void)
{
  uint8_t chauffe = chauffage_on;

  /* L'alim 5 V fournit 1,2 A max : en mode AUTO, le chauffage est mis
     en pause pendant que la pompe tourne */
  if ((mode == MODE_AUTO) && pompe_on)
  {
    chauffe = 0;
  }

  PWM_Regler(TIM_CHANNEL_1, ventilo_on ? 100U : 0U);   /* ventilateur : tout ou rien */
  PWM_Regler(TIM_CHANNEL_4, pompe_on   ? 100U : 0U);   /* pompe : tout ou rien       */
  PWM_Regler(TIM_CHANNEL_3, chauffe     ? 100U : 0U);   /* chauffage : tout ou rien   */
}

/* Éteint tout et remet l'arrosage automatique au début */
static void Tout_Couper(void)
{
  ventilo_on    = 0;
  pompe_on      = 0;
  chauffage_on  = 0;
  etat_arrosage = ARROSAGE_VERIF;
  Actionneurs_Appliquer();
}

/* ================= BOUTONS ================= */
/* Renvoie 1 une seule fois au moment de l'appui (avec anti-rebond) */
static uint8_t Bouton_Appui(Bouton_t *b)
{
  uint8_t  brut       = (HAL_GPIO_ReadPin(b->port, b->pin) == GPIO_PIN_RESET) ? 1U : 0U;
  uint32_t maintenant = HAL_GetTick();

  if (brut != b->dernier_brut)
  {
    b->dernier_brut = brut;
    b->t_changement = maintenant;
  }
  if (((maintenant - b->t_changement) >= ANTIREBOND_MS) && (brut != b->etat_stable))
  {
    b->etat_stable = brut;
    return brut;
  }
  return 0U;
}

/* ================= MODES ================= */
/* BTN3 : passe de AUTO à MANUEL et inversement, en repartant de tout éteint */
static void Mode_Basculer(void)
{
  mode = (mode == MODE_AUTO) ? MODE_MANUEL : MODE_AUTO;
  Tout_Couper();
  if (mode == MODE_AUTO)
  {
    UART_Envoyer(">> Mode AUTO\r\n");
  }
  else
  {
    UART_Envoyer(">> Mode MANUEL : BTN1 ventilo, BTN2 pompe, BTN4 chauffage\r\n");
  }
}

/* AUTO : chauffage si trop froid, ventilateur si trop chaud (avec hystérésis) */
static void Auto_Temperature(void)
{
  if (!temp_valide)   /* capteur débranché ou valeur absurde : par sécurité on coupe */
  {
    chauffage_on = 0;
    ventilo_on   = 0;
    return;
  }

  /* Chauffage : ON sous TEMP_MIN, OFF une fois TEMP_MIN + hystérésis atteint */
  if (temp_dix < TEMP_MIN_DIX)
  {
    chauffage_on = 1;
  }
  else if (temp_dix >= (TEMP_MIN_DIX + HYST_TEMP_DIX))
  {
    chauffage_on = 0;
  }

  /* Ventilateur : ON au-dessus de TEMP_MAX, OFF une fois redescendu de l'hystérésis */
  if (temp_dix > TEMP_MAX_DIX)
  {
    ventilo_on = 1;
  }
  else if (temp_dix <= (TEMP_MAX_DIX - HYST_TEMP_DIX))
  {
    ventilo_on = 0;
  }

  /* Sécurité : jamais chauffage et ventilateur en même temps */
  if (chauffage_on)
  {
    ventilo_on = 0;
  }
}

/* AUTO : arrose pendant une durée qui dépend de la sécheresse, puis attend
   que l'eau diffuse avant de re-mesurer (sans bloquer le programme) */
static void Auto_Arrosage(void)
{
  uint32_t maintenant = HAL_GetTick();

  switch (etat_arrosage)
  {
    case ARROSAGE_VERIF:
      if (!hum_valide)
      {
        duree_pompe = 0;                 /* capteur débranché : on n'arrose pas */
      }
      else if (hum_pct < HUM_TRES_SEC)
      {
        duree_pompe = POMPE_LONG_MS;
      }
      else if (hum_pct < HUM_SEC)
      {
        duree_pompe = POMPE_COURT_MS;
      }
      else
      {
        duree_pompe = 0;
      }

      if (duree_pompe > 0U)
      {
        pompe_on      = 1;
        t_arrosage    = maintenant;
        etat_arrosage = ARROSAGE_POMPE;
        snprintf(tampon, sizeof(tampon), ">> AUTO : arrosage %lu s (H=%u%%)\r\n",
                 (unsigned long)(duree_pompe / 1000U), (unsigned)hum_pct);
        UART_Envoyer(tampon);
      }
      break;

    case ARROSAGE_POMPE:
      if ((maintenant - t_arrosage) >= duree_pompe)
      {
        pompe_on      = 0;
        t_arrosage    = maintenant;
        etat_arrosage = ARROSAGE_ATTENTE;
      }
      break;

    case ARROSAGE_ATTENTE:
    default:
      if ((maintenant - t_arrosage) >= ATTENTE_ARROSAGE_MS)
      {
        etat_arrosage = ARROSAGE_VERIF;
      }
      break;
  }
}

/* MANUEL : chaque bouton allume / éteint son actionneur */
static void Manuel_Gerer(const uint8_t appui[])
{
  if (appui[BTN_VENTILO])
  {
    ventilo_on = (uint8_t)!ventilo_on;
    UART_Envoyer(ventilo_on ? ">> Ventilateur ON\r\n" : ">> Ventilateur OFF\r\n");
  }
  if (appui[BTN_POMPE])
  {
    pompe_on     = (uint8_t)!pompe_on;
    t_pompe_manu = HAL_GetTick();
    UART_Envoyer(pompe_on ? ">> Pompe ON\r\n" : ">> Pompe OFF\r\n");
  }
  if (appui[BTN_CHAUFFAGE])
  {
    chauffage_on = (uint8_t)!chauffage_on;
    UART_Envoyer(chauffage_on ? ">> Chauffage ON\r\n" : ">> Chauffage OFF\r\n");
  }

  /* Sécurité : la pompe ne reste jamais allumée plus de POMPE_MANU_MAX_MS */
  if (pompe_on && ((HAL_GetTick() - t_pompe_manu) >= POMPE_MANU_MAX_MS))
  {
    pompe_on = 0;
    UART_Envoyer(">> Pompe coupee automatiquement (securite)\r\n");
  }
}

/* ================= AFFICHAGE ================= */
/* Terminal série + écran LCD */
static void Afficher(void)
{
  char        txt_t[12];
  long        t_abs    = (long)((temp_dix < 0) ? -temp_dix : temp_dix);
  const char *txt_mode = (mode == MODE_AUTO) ? "AUTO" : "MANU";

  if (temp_valide)
  {
    snprintf(txt_t, sizeof(txt_t), "%s%ld.%ldC", (temp_dix < 0) ? "-" : "", t_abs / 10, t_abs % 10);
  }
  else
  {
    snprintf(txt_t, sizeof(txt_t), "ERR");
  }

  /* Terminal série */
  snprintf(tampon, sizeof(tampon),
           "[%s] T=%s (%umV) | H=%u%% (%umV) | Ven=%s Pom=%s Chf=%s\r\n",
           txt_mode, txt_t, (unsigned)mv_temp, (unsigned)hum_pct, (unsigned)mv_hum,
           ventilo_on ? "ON" : "OFF", pompe_on ? "ON" : "OFF", chauffage_on ? "ON" : "OFF");
  UART_Envoyer(tampon);

  /* Écran LCD : ligne 1 = mesures, ligne 2 = mode + état (1 = allumé) */
  snprintf(ligne, sizeof(ligne), "T:%s H:%u%%", txt_t, (unsigned)hum_pct);
  LCD_Ecrire(0, ligne);
  snprintf(ligne, sizeof(ligne), "%s V:%u P:%u C:%u", txt_mode,
           (unsigned)ventilo_on, (unsigned)pompe_on, (unsigned)chauffage_on);
  LCD_Ecrire(1, ligne);
}

/* ================= LCD HD44780 (mode 4 bits) ================= */
static void delai_us(uint32_t us)
{
  volatile uint32_t n = us * 4U;   /* approximatif à 16 MHz (toujours >= us) */
  while (n--) { }
}

static void LCD_Quartet(uint8_t q)
{
  HAL_GPIO_WritePin(LCD_D4_GPIO_Port, LCD_D4_Pin, (q & 0x01U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(LCD_D5_GPIO_Port, LCD_D5_Pin, (q & 0x02U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(LCD_D6_GPIO_Port, LCD_D6_Pin, (q & 0x04U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(LCD_D7_GPIO_Port, LCD_D7_Pin, (q & 0x08U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(LCD_E_GPIO_Port, LCD_E_Pin, GPIO_PIN_SET);     /* impulsion sur E */
  delai_us(2);
  HAL_GPIO_WritePin(LCD_E_GPIO_Port, LCD_E_Pin, GPIO_PIN_RESET);
  delai_us(50);                                                     /* > 37 µs par commande */
}

static void LCD_Envoyer(uint8_t octet, uint8_t rs)
{
  HAL_GPIO_WritePin(LCD_RS_GPIO_Port, LCD_RS_Pin, rs ? GPIO_PIN_SET : GPIO_PIN_RESET);
  LCD_Quartet(octet >> 4);       /* quartet haut d'abord */
  LCD_Quartet(octet & 0x0FU);    /* puis quartet bas     */
}

static void LCD_Commande(uint8_t cmd)
{
  LCD_Envoyer(cmd, 0U);
  if (cmd <= 0x03U) { HAL_Delay(2); }   /* Clear / Home : 1,52 ms */
}

static void LCD_Init(void)
{
  HAL_Delay(50);                                     /* > 40 ms après la mise sous tension */
  HAL_GPIO_WritePin(LCD_RS_GPIO_Port, LCD_RS_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(LCD_E_GPIO_Port,  LCD_E_Pin,  GPIO_PIN_RESET);
  LCD_Quartet(0x03U); HAL_Delay(5);                  /* séquence d'init (datasheet HD44780) */
  LCD_Quartet(0x03U); HAL_Delay(1);
  LCD_Quartet(0x03U); HAL_Delay(1);
  LCD_Quartet(0x02U); HAL_Delay(1);                  /* passage en mode 4 bits */
  LCD_Commande(0x28U);   /* 4 bits, 2 lignes, police 5x8    */
  LCD_Commande(0x08U);   /* affichage OFF                   */
  LCD_Commande(0x01U);   /* effacer l'écran                 */
  LCD_Commande(0x06U);   /* le curseur avance à droite      */
  LCD_Commande(0x0CU);   /* affichage ON, curseur invisible */
}

/* Écrit une ligne complète (0 ou 1), complétée par des espaces jusqu'à 16 caractères */
static void LCD_Ecrire(uint8_t ligne_lcd, const char *txt)
{
  uint8_t i;
  LCD_Commande((uint8_t)(0x80U | (ligne_lcd ? 0x40U : 0x00U)));
  for (i = 0; i < 16U; i++)
  {
    LCD_Envoyer((*txt != '\0') ? (uint8_t)*txt++ : (uint8_t)' ', 1U);
  }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART2_UART_Init();
  MX_ADC1_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */
  /* ADC : échantillonnage plus long (capteurs lents) + calibration */
  hadc1.Init.SamplingTimeCommon1 = ADC_SAMPLETIME_79CYCLES_5;
  HAL_ADC_Init(&hadc1);
  HAL_ADCEx_Calibration_Start(&hadc1);

  /* PWM : démarrage des 3 canaux (ventilo, pompe, chauffage), tout éteint */
  PWM_Regler(TIM_CHANNEL_1, 0);
  PWM_Regler(TIM_CHANNEL_4, 0);
  PWM_Regler(TIM_CHANNEL_3, 0);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);   /* ventilateur (A6) */
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);   /* pompe (D3)       */
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);   /* chauffage (D6)   */
  Tout_Couper();

  /* LCD */
  LCD_Init();
  LCD_Ecrire(0, "Serre Mandragore");
  LCD_Ecrire(1, "Mode AUTO");

  UART_Envoyer("\r\n===== SERRE MANDRAGORE - STM32G031K8 =====\r\n");
  UART_Envoyer("BTN3 : AUTO/MANUEL | en MANUEL : BTN1 ventilo, BTN2 pompe, BTN4 chauffage\r\n");
  HAL_Delay(1000);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint8_t appui[NB_BOUTONS];
    uint8_t i;

    /* ----- 1) Lecture des 4 boutons (à chaque tour pour l'anti-rebond) ----- */
    for (i = 0; i < NB_BOUTONS; i++)
    {
      appui[i] = Bouton_Appui(&boutons[i]);
    }

    /* ----- 2) BTN3 : bascule AUTO <-> MANUEL ----- */
    if (appui[BTN_MODE])
    {
      Mode_Basculer();
    }

    /* ----- 3) Mesures + régulation de température + affichage (500 ms) ----- */
    if ((HAL_GetTick() - t_mesure) >= PERIODE_MESURE_MS)
    {
      t_mesure = HAL_GetTick();
      Mesurer();
      if (mode == MODE_AUTO)
      {
        Auto_Temperature();
      }
      Afficher();
    }

    /* ----- 4) Commande selon le mode ----- */
    if (mode == MODE_AUTO)
    {
      if (appui[BTN_VENTILO] || appui[BTN_POMPE] || appui[BTN_CHAUFFAGE])
      {
        UART_Envoyer(">> Mode AUTO : appuie sur BTN3 pour passer en MANUEL\r\n");
      }
      if (mesure_ok)
      {
        Auto_Arrosage();
      }
    }
    else
    {
      Manuel_Gerer(appui);
    }

    /* ----- 5) Application sur les sorties ----- */
    Actionneurs_Appliquer();

    HAL_Delay(5);
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSIDiv = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

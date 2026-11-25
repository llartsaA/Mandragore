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
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define VREF_MV           3300U  /* référence ADC = 3,3 V sur le Nucleo      */
#define ADC_MAX           4095U  /* ADC 12 bits                              */
#define NB_MOYENNE        8U     /* nombre de mesures moyennées              */
#define TMP235_OFFSET_MV  500    /* TMP235 : 500 mV à 0 °C, pente 10 mV/°C   */
#define HUM_SEC_MV        2000   /* A CALIBRER : sonde à l'air libre (sec)   */
#define HUM_EAU_MV        1000   /* A CALIBRER : sonde dans un verre d'eau   */
#define PWM_PAS           1000U  /* Counter Period (999) + 1                 */
#define ANTIREBOND_MS     30U
#define PERIODE_AFF_MS    500U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static Bouton_t boutons[3] =
{
  { BTN1_GPIO_Port, BTN1_Pin, 0, 0, 0 },
  { BTN2_GPIO_Port, BTN2_Pin, 0, 0, 0 },
  { BTN3_GPIO_Port, BTN3_Pin, 0, 0, 0 },
};
static const uint8_t niveaux_ventilo[3] = { 0, 60, 100 };  /* en % */
static uint8_t  idx_ventilo = 0;
static uint8_t  pompe_on    = 0;
static uint32_t t_affichage = 0;
static char     tampon[128];
static char     ligne[17];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void     UART_Envoyer(const char *txt);
static uint16_t ADC_Lire_mV(uint32_t canal);
static int32_t  Temperature_dixiemes(uint16_t mv);
static uint8_t  Humidite_pourcent(uint16_t mv);
static void     PWM_Regler(uint32_t canal, uint8_t pourcent);
static uint8_t  Bouton_Appui(Bouton_t *b);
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

/* ================= ADC ================= */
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

/* ================= PWM ================= */
static void PWM_Regler(uint32_t canal, uint8_t pourcent)
{
  __HAL_TIM_SET_COMPARE(&htim3, canal, ((uint32_t)pourcent * PWM_PAS) / 100U);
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
  LCD_Commande(0x28U);   /* 4 bits, 2 lignes, police 5x8   */
  LCD_Commande(0x08U);   /* affichage OFF                  */
  LCD_Commande(0x01U);   /* effacer l'écran                */
  LCD_Commande(0x06U);   /* le curseur avance à droite     */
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

  /* PWM : moteurs à l'arrêt, puis démarrage des 2 canaux */
  PWM_Regler(TIM_CHANNEL_1, 0);
  PWM_Regler(TIM_CHANNEL_4, 0);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);   /* ventilateur (A6) */
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);   /* pompe (D3)       */

  /* LCD */
  LCD_Init();
  LCD_Ecrire(0, "Serre - TEST");
  LCD_Ecrire(1, "Init OK");

  UART_Envoyer("\r\n===== TEST SERRE STM32G031K8 =====\r\n");
  UART_Envoyer("BTN1 : ventilo 0/60/100%  |  BTN2 : pompe ON/OFF  |  BTN3 : STOP\r\n");
  HAL_Delay(1000);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	    /* ----- 1) Boutons ----- */
	    if (Bouton_Appui(&boutons[0]))
	    {
	      idx_ventilo = (uint8_t)((idx_ventilo + 1U) % 3U);
	      snprintf(tampon, sizeof(tampon), ">> BTN1 : ventilo %u %%\r\n", (unsigned)niveaux_ventilo[idx_ventilo]);
	      UART_Envoyer(tampon);
	    }
	    if (Bouton_Appui(&boutons[1]))
	    {
	      pompe_on = (uint8_t)!pompe_on;
	      UART_Envoyer(pompe_on ? ">> BTN2 : pompe ON\r\n" : ">> BTN2 : pompe OFF\r\n");
	    }
	    if (Bouton_Appui(&boutons[2]))
	    {
	      idx_ventilo = 0;
	      pompe_on    = 0;
	      UART_Envoyer(">> BTN3 : STOP, tout est coupe\r\n");
	    }

	    /* ----- 2) Actionneurs ----- */
	    PWM_Regler(TIM_CHANNEL_1, niveaux_ventilo[idx_ventilo]);
	    PWM_Regler(TIM_CHANNEL_4, pompe_on ? 100U : 0U);

	    /* ----- 3) Mesures + affichage toutes les 500 ms ----- */
	    if ((HAL_GetTick() - t_affichage) >= PERIODE_AFF_MS)
	    {
	      uint16_t mv_temp = ADC_Lire_mV(ADC_CHANNEL_4);   /* A2 : TMP235   */
	      uint16_t mv_hum  = ADC_Lire_mV(ADC_CHANNEL_5);   /* A3 : humidité */
	      int32_t  t_dix   = Temperature_dixiemes(mv_temp);
	      long     t_abs   = (long)((t_dix < 0) ? -t_dix : t_dix);
	      uint8_t  hum     = Humidite_pourcent(mv_hum);
	      const char *signe = (t_dix < 0) ? "-" : "";

	      t_affichage = HAL_GetTick();

	      /* Terminal série */
	      snprintf(tampon, sizeof(tampon),
	               "T=%s%ld.%ldC (%umV) | H=%u%% (%umV) | Ven=%u%% Pom=%s | B1=%u B2=%u B3=%u\r\n",
	               signe, t_abs / 10, t_abs % 10, (unsigned)mv_temp,
	               (unsigned)hum, (unsigned)mv_hum,
	               (unsigned)niveaux_ventilo[idx_ventilo], pompe_on ? "ON" : "OFF",
	               (unsigned)boutons[0].etat_stable, (unsigned)boutons[1].etat_stable,
	               (unsigned)boutons[2].etat_stable);
	      UART_Envoyer(tampon);

	      /* Écran LCD */
	      snprintf(ligne, sizeof(ligne), "T:%s%ld.%ldC H:%u%%", signe, t_abs / 10, t_abs % 10, (unsigned)hum);
	      LCD_Ecrire(0, ligne);
	      snprintf(ligne, sizeof(ligne), "Ven:%3u%% Pom:%s", (unsigned)niveaux_ventilo[idx_ventilo], pompe_on ? "ON" : "OFF");
	      LCD_Ecrire(1, ligne);
	    }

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

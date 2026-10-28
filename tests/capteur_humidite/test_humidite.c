/* USER CODE BEGIN PV */
uint16_t adc_moisture_value = 0;
/* USER CODE END PV */


int main(void)
{
  // ... (Initialisations HAL, Clock et ADC1 générées par l'IDE) ...

  /* USER CODE BEGIN 2 */
  // Une calibration initiale de l'ADC est fortement recommandée sur la série G0
  HAL_ADCEx_Calibration_Start(&hadc1);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
      // 1. Démarrer la conversion ADC
      HAL_ADC_Start(&hadc1);

      // 2. Attendre que la conversion soit terminée (timeout de 10ms)
      if (HAL_ADC_PollForConversion(&hadc1, 10) == HAL_OK)
      {
          // Récupération de la valeur brute dans un premier temps
          uint32_t raw_val = HAL_ADC_GetValue(&hadc1);

          // Calcul corrigé avec des nombres décimaux (.0f) pour éviter le résultat égal à 0
          // Note : Cette formule utilise l'échelle théorique (0 à 4095)
          adc_moisture_value = ((4095.0f - raw_val) * 100) / 4095;
      }
      // 4. Arrêter l'ADC pour économiser de l'énergie jusqu'à la prochaine lecture
      HAL_ADC_Stop(&hadc1);

      // Attendre 1 seconde avant la prochaine mesure
      HAL_Delay(1000);

    /* USER CODE END WHILE */
    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

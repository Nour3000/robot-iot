#include <stm32f4xx.h>
#include <stdio.h>
#include <string.h>

#define LCD_ADDR       0x27
#define WIFI_SSID      ""
#define WIFI_PASS      ""
#define TS_KEY         "CLE_THINGSPEAK"
#define MQTT_BROKER    "ADRESSE_BROKER"
#define MQTT_PORT      "1883"
#define MQTT_CLIENT_ID "STM32_Robot"
#define IOT_PERIODE_S  30

/* =============================================================
   VARIABLES GLOBALES
   ============================================================= */

volatile uint16_t adc[3];
volatile uint8_t  flag_adc_pret   = 0;
volatile uint8_t  flag_cmd_prete  = 0;
volatile uint8_t  flag_iot_envoie = 0;
volatile uint32_t secondes        = 0;
uint8_t           iot_tour        = 0;

char     cmd_buf[50];
volatile int cmd_idx = 0;
void Delay(int ncount);

/*
 * tx_buf : buffer global pour l'envoi DMA UART2.
 * DOIT rester global car le DMA continue d'envoyer
 * apres le retour de uart2_envoie_dma().
 */
char     tx_buf[80];
volatile uint8_t tx_occupe = 0;

/*
 * esp_reponse : buffer global pour la reponse de l'ESP32.
 * DOIT rester global pour la meme raison que tx_buf.
 */
char     esp_reponse[120];

uint16_t vitesse    = 200;
uint16_t m1_avant, m1_arriere;
uint16_t m2_avant, m2_arriere;

/* =============================================================
   PROTOTYPES
   ============================================================= */
void init_tim2_declencheur_adc(void);
void init_tim4_horloge_iot(void);
void init_exti0_bouton(void);
void init_adc1_dma(void);
void init_dma2_pour_adc(void);
void init_usart2_bluetooth(void);
void init_dma1_pour_uart2_tx(void);
void init_usart3_esp32(void);
void init_gpio_pwm(void);
void init_tim3_pwm(void);
void init_i2c2_lcd(void);
void init_priorites_nvic(void);

void delai_ms(uint32_t ms);
void uart2_envoie_dma(char *texte, uint16_t taille);
void esp32_envoie_et_lis(char *texte);

void wifi_connexion(void);
void iot_thingspeak(void);
void iot_mqtt(void);
void robot_execute_commande(void);

void lcd_init(void);
void lcd_commande(char c);
void lcd_caractere(char c);
void lcd_texte(char *s);
void lcd_curseur(uint8_t ligne, uint8_t col);
void lcd_envoie_quartet(uint8_t data);

/* =============================================================
   INITIALISATIONS
   ============================================================= */

void init_tim2_declencheur_adc(void)
{
    RCC->APB1ENR |= (1 << 0);
    TIM2->PSC     = 15999;
    TIM2->ARR     = 2999;
    TIM2->CR2    |= TIM_CR2_MMS_1;
}

void init_tim4_horloge_iot(void)
{
    RCC->APB1ENR |= (1 << 2);
    TIM4->PSC     = 15999;
    TIM4->ARR     = 999;
    TIM4->DIER   |= (1 << 0);
    TIM4->CR1    |= (1 << 0);
    NVIC_EnableIRQ(TIM4_IRQn);
}

void init_exti0_bouton(void)
{
    RCC->APB2ENR |= (1 << 14);
    SYSCFG->EXTICR[0] &= ~SYSCFG_EXTICR1_EXTI0;
    EXTI->IMR  |= (1 << 0);
    EXTI->RTSR |= (1 << 0);
    NVIC_EnableIRQ(EXTI0_IRQn);
}

void init_adc1_dma(void)
{
    RCC->AHB1ENR |= (1 << 2);
    GPIOC->MODER |= (3 << 0) | (3 << 2) | (3 << 4);
    RCC->APB2ENR |= (1 << 8);
    ADC1->CR1 = 0;
    ADC1->CR2 = 0;
    ADC1->CR1  |= (1 << 8);
    ADC1->SQR1 |= (2 << 20);
    ADC1->SQR3  = (10 << 0) | (11 << 5) | (12 << 10);
    ADC1->SMPR1 |= (4 << 0) | (4 << 3) | (4 << 6);
    ADC1->CR2 |= ADC_CR2_EXTEN_0;
    ADC1->CR2 |= (6 << 24);
    ADC1->CR2 |= (1 << 8);
    ADC1->CR2 |= (1 << 9);
    ADC1->CR2 |= ADC_CR2_ADON;
}

void init_dma2_pour_adc(void)
{
    RCC->AHB1ENR |= (1 << 22);
    DMA2_Stream0->CR = 0;
    while (DMA2_Stream0->CR & 1);
    DMA2_Stream0->CR |= (0 << 25);
    DMA2_Stream0->CR |= (1 << 13);
    DMA2_Stream0->CR |= (1 << 11);
    DMA2_Stream0->CR |= (1 << 10);
    DMA2_Stream0->CR |= (1 <<  8);
    DMA2_Stream0->CR |= (0 <<  6);
    DMA2_Stream0->CR |= (1 <<  4);
    DMA2_Stream0->PAR  = (uint32_t)&ADC1->DR;
    DMA2_Stream0->M0AR = (uint32_t)adc;
    DMA2_Stream0->NDTR = 3;
    DMA2_Stream0->FCR  = 0;
    DMA2_Stream0->CR |= (1 << 0);
    NVIC_EnableIRQ(DMA2_Stream0_IRQn);
}

void init_usart2_bluetooth(void)
{
    RCC->AHB1ENR |= (1 << 0);
    RCC->APB1ENR |= (1 << 17);
    GPIOA->MODER &= ~((3 << 4) | (3 << 6));
    GPIOA->MODER |=  ((2 << 4) | (2 << 6));
    GPIOA->AFR[0] &= ~((0xF << 8) | (0xF << 12));
    GPIOA->AFR[0] |=  ((7 << 8) | (7 << 12));
    USART2->BRR = 0x0683;
    USART2->CR1 = 0;
    USART2->CR1 |= (1 << 3);
    USART2->CR1 |= (1 << 2);
    USART2->CR1 |= (1 << 5);
    USART2->CR1 |= (1 << 4);
    USART2->CR3 |= (1 << 7);
    USART2->CR1 |= (1 << 13);
    NVIC_EnableIRQ(USART2_IRQn);
}

void init_dma1_pour_uart2_tx(void)
{
    RCC->AHB1ENR |= (1 << 21);
    DMA1_Stream6->CR = 0;
    while (DMA1_Stream6->CR & 1);
    DMA1_Stream6->CR |= (4 << 25);
    DMA1_Stream6->CR |= (0 << 13);
    DMA1_Stream6->CR |= (0 << 11);
    DMA1_Stream6->CR |= (1 << 10);
    DMA1_Stream6->CR &= ~(1 << 8);
    DMA1_Stream6->CR |= (1 << 6);
    DMA1_Stream6->CR |= (1 << 4);
    DMA1_Stream6->PAR = (uint32_t)&USART2->DR;
    NVIC_EnableIRQ(DMA1_Stream6_IRQn);
}

/*
 * USART3 : liaison avec l'ESP32 ET visible sur HTerm
 * via FTDI branche sur PC10/PC11 de l'autre cote de la carte.
 * PC10 = TX (STM32 -> ESP32 et HTerm voit aussi)
 * PC11 = RX (ESP32 -> STM32 et HTerm voit aussi)
 * RE active pour pouvoir lire les reponses de l'ESP32.
 */
void init_usart3_esp32(void)
{
    RCC->APB1ENR |= (1 << 18);
    RCC->AHB1ENR |= (1 << 2);
    GPIOC->MODER &= ~((3 << 20) | (3 << 22));
    GPIOC->MODER |=  ((2 << 20) | (2 << 22));
    GPIOC->AFR[1] &= ~((0xF << 8) | (0xF << 12));
    GPIOC->AFR[1] |=  ((7 << 8) | (7 << 12));
    USART3->BRR = 0x8B;
    USART3->CR1 = 0;
    USART3->CR1 |= (1 << 3);   /* TE : emetteur */
    USART3->CR1 |= (1 << 2);   /* RE : recepteur */
    USART3->CR1 |= (1 << 13);  /* UE */
}

void init_gpio_pwm(void)
{
    RCC->AHB1ENR |= (1 << 0) | (1 << 1);
    GPIOA->MODER &= ~((3 << 12) | (3 << 14));
    GPIOA->MODER |=  ((2 << 12) | (2 << 14));
    GPIOA->AFR[0] &= ~((0xF << 24) | (0xF << 28));
    GPIOA->AFR[0] |=  ((2 << 24)   | (2 << 28));
    GPIOB->MODER &= ~((3 << 0) | (3 << 2));
    GPIOB->MODER |=  ((2 << 0) | (2 << 2));
    GPIOB->AFR[0] &= ~((0xF << 0) | (0xF << 4));
    GPIOB->AFR[0] |=  ((2 << 0)   | (2 << 4));
}

void init_tim3_pwm(void)
{
    RCC->APB1ENR |= (1 << 1);
    TIM3->PSC     = 15;
    TIM3->ARR     = 999;
    TIM3->CCMR1  |= (6 << 4) | (6 << 12);
    TIM3->CCMR2  |= (6 << 4) | (6 << 12);
    TIM3->CCER   |= (1 << 0) | (1 << 4) | (1 << 8) | (1 << 12);
    TIM3->CCR1 = TIM3->CCR2 = TIM3->CCR3 = TIM3->CCR4 = 0;
    TIM3->CR1 |= (1 << 0);
}

void init_i2c2_lcd(void)
{
    RCC->AHB1ENR |= (1 << 1);
    RCC->APB1ENR |= (1 << 22);
    GPIOB->MODER  &= ~((3 << 20) | (3 << 22));
    GPIOB->MODER  |=  ((2 << 20) | (2 << 22));
    GPIOB->OTYPER |=   (1 << 10) | (1 << 11);
    GPIOB->PUPDR  &= ~((3 << 20) | (3 << 22));
    GPIOB->OSPEEDR|=  (3 << 20) | (3 << 22);
    GPIOB->AFR[1] &= ~((0xF << 8) | (0xF << 12));
    GPIOB->AFR[1] |=  ((4 << 8)   | (4 << 12));
    I2C2->CR1  = I2C_CR1_SWRST;
    I2C2->CR1  = 0;
    I2C2->CR2  = 16;
    I2C2->CCR  = 80;
    I2C2->TRISE = 17;
    I2C2->CR1 |= I2C_CR1_PE;
}

void init_priorites_nvic(void)
{
    NVIC_SetPriority(USART2_IRQn,       0);
    NVIC_SetPriority(EXTI0_IRQn,        1);
    NVIC_SetPriority(TIM4_IRQn,         2);
    NVIC_SetPriority(DMA2_Stream0_IRQn, 3);
    NVIC_SetPriority(DMA1_Stream6_IRQn, 4);
}

/* =============================================================
   FONCTIONS UTILITAIRES
   ============================================================= */

void delai_ms(uint32_t ms)
{
    for (volatile uint32_t i = 0; i < ms * 1600; i++);
}

/*
 * uart2_envoie_dma() : envoi non bloquant via DMA vers HC-06.
 * Le buffer passe en parametre DOIT etre global (tx_buf ou esp_reponse).
 */
void uart2_envoie_dma(char *texte, uint16_t taille)
{
    while (tx_occupe);
    tx_occupe = 1;
    DMA1_Stream6->CR &= ~(1 << 0);
    while (DMA1_Stream6->CR & 1);
    DMA1->HIFCR |= (0x3F << 16);
    DMA1_Stream6->M0AR = (uint32_t)texte;
    DMA1_Stream6->NDTR = taille;
    DMA1_Stream6->CR  |= (1 << 0);
    USART2->SR &= ~(1 << 6);
}

/*
 * esp32_envoie_et_lis() :
 *
 * 1. Envoie la commande AT vers l'ESP32 sur USART3 (PC10).
 *    HTerm voit cette commande directement sur PC10 via FTDI.
 *
 * 2. Lit la reponse de l'ESP32 sur PC11 (RX).
 *    HTerm voit aussi cette reponse directement sur PC11 via FTDI.
 *    Donc HTerm voit TOUT sans qu'on ait besoin de faire quoi que ce soit.
 *
 * 3. Stocke la reponse dans esp_reponse[] (global) et l'envoie
 *    aussi vers le telephone via UART2/HC-06 pour que l'utilisateur
 *    puisse voir les reponses sur son telephone.
 *
 * Timeout 3s pour le premier octet, silence 10ms = fin de reponse.
 */
void esp32_envoie_et_lis(char *texte)
{
    int idx = 0;
    uint32_t timeout;

    /* Vider le buffer RX avant d'envoyer */
    while (USART3->SR & USART_SR_RXNE)
    {
        volatile char flush = USART3->DR;
        (void)flush;
    }

    /* Envoyer la commande AT vers l'ESP32 */
    /* HTerm voit cette commande sur PC10 directement */
    char *p = texte;
    while (*p)
    {
        while ((USART3->SR & (1 << 7)) == 0);
        USART3->DR = *p++;
    }

    /* Attendre le premier octet de reponse (timeout 3s) */
    timeout = 3000 * 1600;
    while (!(USART3->SR & USART_SR_RXNE))
    {
        if (--timeout == 0) goto fin;
    }

    /* Lire la reponse jusqu'au silence de 10ms */
    /* HTerm voit cette reponse sur PC11 directement */
    while (idx < 118)
    {
        timeout = 10 * 1600;
        while (!(USART3->SR & USART_SR_RXNE))
        {
            if (--timeout == 0) goto fin;
        }
        esp_reponse[idx++] = (char)USART3->DR;
    }

fin:
    esp_reponse[idx] = '\0';

    /*
     * Envoyer aussi la reponse vers le telephone Bluetooth.
     * esp_reponse est global donc le DMA peut l'envoyer
     * en toute securite apres le retour de cette fonction.
     */
    if (idx > 0)
    {
        while (tx_occupe);
        uart2_envoie_dma(esp_reponse, idx);
        while (tx_occupe);
    }
}

/* =============================================================
   WIFI ET IoT
   ============================================================= */

void wifi_connexion(void)
{
    delai_ms(2000);
    esp32_envoie_et_lis("AT\r\n");
    delai_ms(500);
    esp32_envoie_et_lis("AT+CWMODE=1\r\n");
    delai_ms(500);
    esp32_envoie_et_lis("AT+CWJAP=\"" WIFI_SSID "\",\"" WIFI_PASS "\"\r\n");
    delai_ms(8000);
}

/*
 * iot_thingspeak() :
 *
 * Requete HTTP correcte avec :
 *   - version HTTP/1.1
 *   - header Host obligatoire
 *   - header Connection: close
 *   - ligne vide finale \r\n OBLIGATOIRE
 *     (sans elle le serveur attend et ne repond jamais)
 *
 * On attend 1500ms apres AT+CIPSEND pour laisser l'ESP32
 * envoyer le prompt ">" avant d'envoyer les donnees.
 */
void iot_thingspeak(void)
{
    char requete[200];
    char cmd[50];

    sprintf(requete,
        "GET /update?api_key=" TS_KEY
        "&field1=%u&field2=%u&field3=%u HTTP/1.1\r\n"
        "Host: api.thingspeak.com\r\n"
        "Connection: close\r\n"
        "\r\n",
        (unsigned)adc[0], (unsigned)adc[1], (unsigned)adc[2]);

    esp32_envoie_et_lis("AT+CIPSTART=\"TCP\",\"api.thingspeak.com\",80\r\n");
    delai_ms(2000);

    sprintf(cmd, "AT+CIPSEND=%d\r\n", (int)strlen(requete));
    esp32_envoie_et_lis(cmd);

    /* Attendre le prompt ">" de l'ESP32 avant d'envoyer les donnees */
    delai_ms(1500);

    esp32_envoie_et_lis(requete);
    delai_ms(4000);

    esp32_envoie_et_lis("AT+CIPCLOSE\r\n");
    delai_ms(500);
}

/*
 * iot_mqtt() :
 *
 * scheme=1 dans AT+MQTTUSERCFG = MQTT sans TLS.
 * Pour broker local Mosquitto sans authentification.
 * Topics : robot/adc_1 / robot/adc_2 / robot/adc_3
 *
 * Si AT+MQTTCONN repond ERROR essayer scheme=0 a la place de 1.
 */
void iot_mqtt(void)
{
    char cmd[130];
    char val[16];

    esp32_envoie_et_lis(
        "AT+MQTTUSERCFG=0,1,\"" MQTT_CLIENT_ID "\",\"\",\"\",0,0,\"\"\r\n");
    delai_ms(1000);

    sprintf(cmd, "AT+MQTTCONN=0,\"" MQTT_BROKER "\"," MQTT_PORT ",0\r\n");
    esp32_envoie_et_lis(cmd);
    delai_ms(3000);

    sprintf(val, "%u", (unsigned)adc[0]);
    sprintf(cmd, "AT+MQTTPUB=0,\"robot/adc_1\",\"%s\",1,0\r\n", val);
    esp32_envoie_et_lis(cmd);
    delai_ms(800);

    sprintf(val, "%u", (unsigned)adc[1]);
    sprintf(cmd, "AT+MQTTPUB=0,\"robot/adc_2\",\"%s\",1,0\r\n", val);
    esp32_envoie_et_lis(cmd);
    delai_ms(800);

    sprintf(val, "%u", (unsigned)adc[2]);
    sprintf(cmd, "AT+MQTTPUB=0,\"robot/adc_3\",\"%s\",1,0\r\n", val);
    esp32_envoie_et_lis(cmd);
    delai_ms(800);

    esp32_envoie_et_lis("AT+MQTTCLEAN=0\r\n");
    delai_ms(500);
}

/* =============================================================
   COMMANDE ROBOT
   ============================================================= */

void robot_execute_commande(void)
{
    if (strstr(cmd_buf, "AVANCE")  ||
        strstr(cmd_buf, "ARRIERE") ||
        strstr(cmd_buf, "GAUCHE")  ||
        strstr(cmd_buf, "DROITE"))
    {
        if (vitesse < 900) vitesse += 100;
    }

    m1_avant = m1_arriere = m2_avant = m2_arriere = 0;

    if (strstr(cmd_buf, "AVANCE"))
    {
        m1_avant = vitesse;
        m2_avant = vitesse;
    }
    else if (strstr(cmd_buf, "ARRIERE"))
    {
        m1_arriere = vitesse;
        m2_arriere = vitesse;
    }
    else if (strstr(cmd_buf, "GAUCHE"))
    {
        m1_avant = vitesse;
        m2_avant = vitesse / 2;
    }
    else if (strstr(cmd_buf, "DROITE"))
    {
        m1_avant = vitesse / 2;
        m2_avant = vitesse;
    }
    else if (strstr(cmd_buf, "STOP"))
    {
        vitesse = 200;
    }

    TIM3->CCR1 = m1_avant;
    TIM3->CCR2 = m1_arriere;
    TIM3->CCR3 = m2_avant;
    TIM3->CCR4 = m2_arriere;

    sprintf(tx_buf, "CMD:%s|V=%u\r\n", cmd_buf, vitesse);
    uart2_envoie_dma(tx_buf, strlen(tx_buf));

    cmd_buf[0] = '\0';
}

/* =============================================================
   LCD I2C
   ============================================================= */

void lcd_envoie_quartet(uint8_t data)
{
    while (!(I2C2->SR1 & I2C_SR1_TXE));
    I2C2->DR = data;
    for (volatile int i = 0; i < 200; i++);
    while (!(I2C2->SR1 & I2C_SR1_TXE));
}

void lcd_commande(char c)
{
    char haut = c & 0xF0;
    char bas  = (c << 4) & 0xF0;
    I2C2->CR1 |= I2C_CR1_START;
    while (!(I2C2->SR1 & I2C_SR1_SB));
    I2C2->DR = LCD_ADDR << 1;
    while (!(I2C2->SR1 & I2C_SR1_ADDR));
    volatile int tmp = I2C2->SR2; (void)tmp;
    lcd_envoie_quartet(haut | 0x0C);
    lcd_envoie_quartet(haut | 0x08);
    lcd_envoie_quartet(bas  | 0x0C);
    lcd_envoie_quartet(bas  | 0x08);
    I2C2->CR1 |= I2C_CR1_STOP;
}

void lcd_caractere(char c)
{
    char haut = c & 0xF0;
    char bas  = (c << 4) & 0xF0;
    I2C2->CR1 |= I2C_CR1_START;
    while (!(I2C2->SR1 & I2C_SR1_SB));
    I2C2->DR = LCD_ADDR << 1;
    while (!(I2C2->SR1 & I2C_SR1_ADDR));
    volatile int tmp = I2C2->SR2; (void)tmp;
    lcd_envoie_quartet(haut | 0x0D);
    lcd_envoie_quartet(haut | 0x09);
    lcd_envoie_quartet(bas  | 0x0D);
    lcd_envoie_quartet(bas  | 0x09);
    I2C2->CR1 |= I2C_CR1_STOP;
}

void lcd_texte(char *s)
{
    while (*s) lcd_caractere(*s++);
}

void lcd_curseur(uint8_t ligne, uint8_t col)
{
    uint8_t pos = (ligne == 0) ? (0x80 + col) : (0xC0 + col);
    lcd_commande(pos);
}

void lcd_init(void)
{
    delai_ms(50);
    lcd_commande(0x30); delai_ms(5);
    lcd_commande(0x30); delai_ms(1);
    lcd_commande(0x30); delai_ms(1);
    lcd_commande(0x20); delai_ms(1);
    lcd_commande(0x28);
    lcd_commande(0x08);
    lcd_commande(0x01); delai_ms(2);
    lcd_commande(0x06);
    lcd_commande(0x0C);
}

/* =============================================================
   MAIN
   ============================================================= */

int main(void)
{
    init_exti0_bouton();
    init_tim2_declencheur_adc();
    init_adc1_dma();
    init_dma2_pour_adc();
    init_usart2_bluetooth();
    init_dma1_pour_uart2_tx();
    init_usart3_esp32();
    init_gpio_pwm();
    init_tim3_pwm();
    init_i2c2_lcd();
    init_tim4_horloge_iot();
    init_priorites_nvic();

    lcd_init();
    delai_ms(300);
    lcd_curseur(0, 0);
    lcd_texte("Robot IoT  v4.0");

    lcd_curseur(1, 0);
    lcd_texte("WiFi connect...");
    wifi_connexion();
    lcd_curseur(1, 0);
    lcd_texte("WiFi OK!       ");
    delai_ms(1000);

    char ligne_lcd[17];

    while (1)
    {
        /* === 1. Commandes robot : traitement immediat === */
        if (flag_cmd_prete)
        {
            flag_cmd_prete = 0;
            robot_execute_commande();
        }

        /* === 2. Nouvelles valeurs ADC : LCD + telephone === */
        if (flag_adc_pret)
        {
            flag_adc_pret = 0;

            /* Afficher les 3 valeurs sur la ligne 1 du LCD */
            lcd_curseur(1, 0);
            sprintf(ligne_lcd, "%4u %4u %4u  ",
                    (unsigned)adc[0],
                    (unsigned)adc[1],
                    (unsigned)adc[2]);
            lcd_texte(ligne_lcd);

            /* Envoyer les 3 valeurs ADC vers le telephone */
            sprintf(tx_buf, "ADC:%u %u %u\r\n",
                    (unsigned)adc[0],
                    (unsigned)adc[1],
                    (unsigned)adc[2]);
            uart2_envoie_dma(tx_buf, strlen(tx_buf));
        }

        /* === 3. Envoi IoT toutes les 30 secondes === */
        if (flag_iot_envoie)
        {
            flag_iot_envoie = 0;

            if (iot_tour == 0)
            {
                /* Tour 0 : ThingSpeak */
                lcd_curseur(0, 0);
                lcd_texte("->ThingSpeak... ");
                iot_thingspeak();

                /* Confirmer sur le telephone */
                sprintf(tx_buf, "TS OK:%u %u %u\r\n",
                        (unsigned)adc[0],
                        (unsigned)adc[1],
                        (unsigned)adc[2]);
                uart2_envoie_dma(tx_buf, strlen(tx_buf));
                iot_tour = 1;
            }
            else
            {
                /* Tour 1 : MQTT Mosquitto local */
                lcd_curseur(0, 0);
                lcd_texte("->MQTT local... ");
                iot_mqtt();

                /* Confirmer sur le telephone */
                sprintf(tx_buf, "MQTT OK:%u %u %u\r\n",
                        (unsigned)adc[0],
                        (unsigned)adc[1],
                        (unsigned)adc[2]);
                uart2_envoie_dma(tx_buf, strlen(tx_buf));
                iot_tour = 0;
            }

            lcd_curseur(0, 0);
            lcd_texte("Robot IoT  OK   ");
        }
    }
}

/* =============================================================
   IRQ HANDLERS
   ============================================================= */

void EXTI0_IRQHandler(void)
{
    if (EXTI->PR & (1 << 0))
    {
        TIM2->CR1 |= (1 << 0);
        EXTI->PR   = (1 << 0);
    }
}

void TIM4_IRQHandler(void)
{
    if (TIM4->SR & (1 << 0))
    {
        TIM4->SR &= ~(1 << 0);
        secondes++;
        if (secondes >= IOT_PERIODE_S)
        {
            secondes = 0;
            flag_iot_envoie = 1;
        }
    }
}

void DMA2_Stream0_IRQHandler(void)
{
    if (DMA2->LISR & (1 << 5))
    {
        DMA2->LIFCR  |= (1 << 5);
        flag_adc_pret = 1;
    }
}

void DMA1_Stream6_IRQHandler(void)
{
    if (DMA1->HISR & (1 << 21))
    {
        DMA1->HIFCR |= (1 << 21);
        tx_occupe = 0;
    }
}

void USART2_IRQHandler(void)
{
    if (USART2->SR & USART_SR_RXNE)
    {
        char c = USART2->DR;
        if (cmd_idx < (int)(sizeof(cmd_buf) - 1))
        {
            cmd_buf[cmd_idx++] = c;
            cmd_buf[cmd_idx]   = '\0';
        }
        else
        {
            cmd_idx = 0;
        }
    }

    if (USART2->SR & USART_SR_IDLE)
    {
        volatile uint32_t tmp = USART2->SR;
        tmp = USART2->DR;
        (void)tmp;
        flag_cmd_prete = 1;
        cmd_idx = 0;
    }
}
void Delay(int ncount)
{volatile int i, j;
for(i = 0; i < ncount; i++)
{for(j = 0; j < 1000; j++);}}

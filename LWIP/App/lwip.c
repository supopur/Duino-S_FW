/* USER CODE BEGIN Header */
/**
 ******************************************************************************
  * File Name          : LWIP.c
  * Description        : This file provides initialization code for LWIP
  *                      middleWare.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "lwip.h"
#include "lwip/init.h"
#include "lwip/netif.h"
#include "lwip/etharp.h"
#include "lwip/tcpip.h"
#if (defined ( __CC_ARM ) || defined (__ARMCC_VERSION))  /* MDK ARM Compiler */
#include "lwip/sio.h"
#endif /* MDK ARM Compiler */
#include "ethernetif.h"
#include <string.h>

/* USER CODE BEGIN 0 */
#include "lwip/apps/mdns.h"
#include "lwip/apps/netbiosns.h"
#include "lwip/dns.h"
#include "plc_hal.h"

static char g_lwip_hostname[16] = "duinos";
static char g_lwip_netbios[16]  = "DUINOS";
static uint8_t g_lwip_mdns_inited = 0U;
static uint16_t g_lwip_mdnsPort = 0U;
/* Address config last given to the netif: a save that leaves it alone must not restart DHCP
 * or drop the address, which would abort every TCP connection. */
static uint8_t    g_lwip_appliedMode = 0xFFU;
static ip4_addr_t g_lwip_appliedIp;
static ip4_addr_t g_lwip_appliedMask;
static ip4_addr_t g_lwip_appliedGw;
static struct netif_ext_callback g_lwip_dnsExtCb;
#if LWIP_DNS
static ip_addr_t  g_lwip_dhcpDns[DNS_MAX_SERVERS];
#endif

static void format_hostnames(const char *p_unitName)
{
  size_t len = 0U;
  if (p_unitName != NULL)
  {
    for (size_t i = 0U; i < 15U && p_unitName[i] != '\0'; i++)
    {
      char c = p_unitName[i];
      if (c >= 'A' && c <= 'Z')
      {
        g_lwip_hostname[len] = (char)(c + ('a' - 'A'));
        g_lwip_netbios[len]  = c;
        len++;
      }
      else if (c >= 'a' && c <= 'z')
      {
        g_lwip_hostname[len] = c;
        g_lwip_netbios[len]  = (char)(c - ('a' - 'A'));
        len++;
      }
      else if ((c >= '0' && c <= '9') || c == '-')
      {
        g_lwip_hostname[len] = c;
        g_lwip_netbios[len]  = c;
        len++;
      }
      else if (c == ' ' || c == '_')
      {
        if (len > 0U && g_lwip_hostname[len - 1U] != '-')
        {
          g_lwip_hostname[len] = '-';
          g_lwip_netbios[len]  = '-';
          len++;
        }
      }
    }
  }
  while (len > 0U && g_lwip_hostname[len - 1U] == '-')
  {
    len--;
  }
  if (len == 0U)
  {
    strcpy(g_lwip_hostname, "duinos");
    strcpy(g_lwip_netbios, "DUINOS");
  }
  else
  {
    g_lwip_hostname[len] = '\0';
    g_lwip_netbios[len]  = '\0';
  }
}

/* Static mode has no DHCP-provided DNS server: use the gateway (usually the router's resolver)
 * and 1.1.1.1 as the fallback. */
static void set_static_dns(const ip4_addr_t *p_gw)
{
#if LWIP_DNS
  ip_addr_t fallback;
  IP_ADDR4(&fallback, 1U, 1U, 1U, 1U);
  if (!ip4_addr_isany_val(*p_gw))
  {
    ip_addr_t primary;
    ip_addr_copy_from_ip4(primary, *p_gw);
    dns_setserver(0U, &primary);
    dns_setserver(1U, &fallback);
  }
  else
  {
    dns_setserver(0U, &fallback);
    dns_setserver(1U, NULL);
  }
#else
  (void)p_gw;
#endif
}

#if LWIP_DNS
static bool get_custom_dns(ip_addr_t *p_out)
{
  const ProtUnitConfigExt_t *p_ext = PLC_HAL_GetUnitConfigExt();
  if (p_ext == NULL ||
      (p_ext->dnsServer[0] | p_ext->dnsServer[1] | p_ext->dnsServer[2] | p_ext->dnsServer[3]) == 0U)
  {
    return false;
  }
  if (p_out != NULL)
  {
    IP_ADDR4(p_out, p_ext->dnsServer[0], p_ext->dnsServer[1], p_ext->dnsServer[2], p_ext->dnsServer[3]);
  }
  return true;
}
#endif

static void apply_dns(uint8_t mode, const ip4_addr_t *p_gw)
{
#if LWIP_DNS
  ip_addr_t custom;
  if (get_custom_dns(&custom))
  {
    dns_setserver(0U, &custom);
    dns_setserver(1U, NULL);
    return;
  }
  if (mode == 1U)
  {
    set_static_dns(p_gw);
  }
  else
  {
    for (u8_t i = 0U; i < DNS_MAX_SERVERS; i++)
    {
      dns_setserver(i, !ip_addr_isany(&g_lwip_dhcpDns[i]) ? &g_lwip_dhcpDns[i] : NULL);
    }
  }
#else
  (void)mode;
  (void)p_gw;
#endif
}

static void dns_netif_ext_cb(struct netif *netif, netif_nsc_reason_t reason, const netif_ext_callback_args_t *args)
{
  (void)netif;
  (void)args;
#if LWIP_DNS
  if ((reason & (LWIP_NSC_IPV4_SETTINGS_CHANGED | LWIP_NSC_IPV4_ADDRESS_CHANGED | LWIP_NSC_IPV4_GATEWAY_CHANGED)) != 0U &&
      g_lwip_appliedMode == 0U)
  {
    /* Snapshot DHCP-supplied servers so switching dnsServer back to 0.0.0.0 restores them. */
    for (u8_t i = 0U; i < DNS_MAX_SERVERS; i++)
    {
      const ip_addr_t *p_srv = dns_getserver(i);
      if (p_srv != NULL)
      {
        ip_addr_copy(g_lwip_dhcpDns[i], *p_srv);
      }
      else
      {
        ip_addr_set_zero(&g_lwip_dhcpDns[i]);
      }
    }
    ip_addr_t custom;
    if (get_custom_dns(&custom))
    {
      dns_setserver(0U, &custom);
      dns_setserver(1U, NULL);
    }
  }
#else
  (void)reason;
#endif
}

static void apply_dns_cb(void *arg)
{
  (void)arg;
  apply_dns(g_lwip_appliedMode, &g_lwip_appliedGw);
}

static void record_applied(uint8_t mode, const ip4_addr_t *p_ip, const ip4_addr_t *p_mask, const ip4_addr_t *p_gw)
{
  g_lwip_appliedMode = mode;
  ip4_addr_copy(g_lwip_appliedIp, *p_ip);
  ip4_addr_copy(g_lwip_appliedMask, *p_mask);
  ip4_addr_copy(g_lwip_appliedGw, *p_gw);
}

static void init_mdns_netbios_cb(void *arg)
{
  struct netif *netif = (struct netif *)arg;
  const ProtUnitConfig_t *cfg = PLC_HAL_GetUnitConfig();
  uint16_t port = (cfg != NULL && cfg->tcpPort != 0U) ? cfg->tcpPort : 5020U;
  format_hostnames(cfg != NULL ? cfg->unitName : "duinos");
  netif_set_hostname(netif, g_lwip_hostname);
  netbiosns_init();
  netbiosns_set_name(g_lwip_netbios);
  mdns_resp_init();
  mdns_resp_add_netif(netif, g_lwip_hostname, 255);
  mdns_resp_add_service(netif, g_lwip_hostname, "_maraprot", DNSSD_PROTO_TCP, port, 255, NULL, NULL);
  g_lwip_mdnsPort = port;
  g_lwip_mdns_inited = 1U;
}

static void apply_unit_config_cb(void *arg)
{
  struct netif *netif = (struct netif *)arg;
  const ProtUnitConfig_t *cfg = PLC_HAL_GetUnitConfig();
  if (cfg == NULL || netif == NULL)
  {
    return;
  }

  uint16_t port = (cfg->tcpPort != 0U) ? cfg->tcpPort : 5020U;
  char oldName[sizeof(g_lwip_hostname)];
  memcpy(oldName, g_lwip_hostname, sizeof(oldName));
  format_hostnames(cfg->unitName);
  bool nameChanged = (strcmp(oldName, g_lwip_hostname) != 0);
  if (nameChanged)
  {
    netif_set_hostname(netif, g_lwip_hostname);
    netbiosns_set_name(g_lwip_netbios);
  }

  uint8_t mode = (cfg->ipMode == 1U) ? 1U : 0U;
  ip4_addr_t newIp, newMask, newGw;
  if (mode == 1U)
  {
    IP4_ADDR(&newIp,   cfg->staticIp[0],   cfg->staticIp[1],   cfg->staticIp[2],   cfg->staticIp[3]);
    IP4_ADDR(&newMask, cfg->subnetMask[0], cfg->subnetMask[1], cfg->subnetMask[2], cfg->subnetMask[3]);
    IP4_ADDR(&newGw,   cfg->gateway[0],    cfg->gateway[1],    cfg->gateway[2],    cfg->gateway[3]);
  }
  else
  {
    ip4_addr_set_zero(&newIp);
    ip4_addr_set_zero(&newMask);
    ip4_addr_set_zero(&newGw);
  }
  bool addrChanged = (mode != g_lwip_appliedMode) ||
                     (mode == 1U && (!ip4_addr_cmp(&newIp, &g_lwip_appliedIp) ||
                                     !ip4_addr_cmp(&newMask, &g_lwip_appliedMask) ||
                                     !ip4_addr_cmp(&newGw, &g_lwip_appliedGw)));
  if (addrChanged)
  {
#if LWIP_DHCP
    dhcp_stop(netif);
#endif
    record_applied(mode, &newIp, &newMask, &newGw);
    netif_set_addr(netif, &newIp, &newMask, &newGw);
    if (mode == 1U)
    {
#if LWIP_DNS
      memset(g_lwip_dhcpDns, 0, sizeof(g_lwip_dhcpDns));
#endif
      apply_dns(1U, &newGw);
      if (netif_is_up(netif) && netif_is_link_up(netif) && !ip4_addr_isany_val(newIp))
      {
        etharp_gratuitous(netif);
      }
    }
#if LWIP_DHCP
    else
    {
      apply_dns(0U, &newGw);
      dhcp_start(netif);
    }
#endif
  }

  /* An address change alone is announced by mDNS's own netif callback. */
  if (g_lwip_mdns_inited && (nameChanged || port != g_lwip_mdnsPort))
  {
    mdns_resp_remove_netif(netif);
    mdns_resp_add_netif(netif, g_lwip_hostname, 255);
    mdns_resp_add_service(netif, g_lwip_hostname, "_maraprot", DNSSD_PROTO_TCP, port, 255, NULL, NULL);
    mdns_resp_announce(netif);
    g_lwip_mdnsPort = port;
  }
}
/* USER CODE END 0 */
/* Private function prototypes -----------------------------------------------*/
static void ethernet_link_status_updated(struct netif *netif);
/* ETH Variables initialization ----------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */

/* Variables Initialization */
struct netif gnetif;
ip4_addr_t ipaddr;
ip4_addr_t netmask;
ip4_addr_t gw;
/* USER CODE BEGIN OS_THREAD_ATTR_CMSIS_RTOS_V2 */
#define INTERFACE_THREAD_STACK_SIZE ( 1024 )
osThreadAttr_t attributes;
/* USER CODE END OS_THREAD_ATTR_CMSIS_RTOS_V2 */

/* USER CODE BEGIN 2 */

/* USER CODE END 2 */

/**
  * LwIP initialization function
  */
void MX_LWIP_Init(void)
{
  /* Initialize the LwIP stack with RTOS */
  tcpip_init( NULL, NULL );

  const ProtUnitConfig_t *cfg = PLC_HAL_GetUnitConfig();
  if (cfg != NULL && cfg->ipMode == 1U)
  {
    /* Static IPv4 address from persisted unit config */
    IP4_ADDR(&ipaddr,  cfg->staticIp[0],   cfg->staticIp[1],   cfg->staticIp[2],   cfg->staticIp[3]);
    IP4_ADDR(&netmask, cfg->subnetMask[0], cfg->subnetMask[1], cfg->subnetMask[2], cfg->subnetMask[3]);
    IP4_ADDR(&gw,      cfg->gateway[0],    cfg->gateway[1],    cfg->gateway[2],    cfg->gateway[3]);
  }
  else
  {
    /* IP addresses initialization with DHCP (IPv4) */
    ipaddr.addr = 0;
    netmask.addr = 0;
    gw.addr = 0;
  }

  /* The tcpip thread already runs its timers: raw lwIP calls from here need the core lock. */
  LOCK_TCPIP_CORE();

  /* add the network interface (IPv4/IPv6) with RTOS */
  netif_add(&gnetif, &ipaddr, &netmask, &gw, NULL, &ethernetif_init, &tcpip_input);

  /* Registers the default network interface */
  netif_set_default(&gnetif);

  /* We must always bring the network interface up connection or not... */
  netif_set_up(&gnetif);

  /* Set the link callback function, this function is called on change of link status*/
  netif_set_link_callback(&gnetif, ethernet_link_status_updated);
  netif_add_ext_callback(&g_lwip_dnsExtCb, dns_netif_ext_cb);

  /* Create the Ethernet link handler thread */
/* USER CODE BEGIN H7_OS_THREAD_NEW_CMSIS_RTOS_V2 */
  memset(&attributes, 0x0, sizeof(osThreadAttr_t));
  attributes.name = "EthLink";
  attributes.stack_size = INTERFACE_THREAD_STACK_SIZE;
  attributes.priority = osPriorityBelowNormal;
  osThreadNew(ethernet_link_thread, &gnetif, &attributes);
/* USER CODE END H7_OS_THREAD_NEW_CMSIS_RTOS_V2 */

  uint8_t initMode = (cfg != NULL && cfg->ipMode == 1U) ? 1U : 0U;
  record_applied(initMode, &ipaddr, &netmask, &gw);
#if LWIP_DHCP
  if (initMode == 0U)
  {
    /* Start DHCP negotiation for a network interface (IPv4) */
    dhcp_start(&gnetif);
  }
#endif /* LWIP_DHCP */
  apply_dns(initMode, &gw);

  UNLOCK_TCPIP_CORE();

/* USER CODE BEGIN 3 */
  tcpip_callback(init_mdns_netbios_cb, &gnetif);
/* USER CODE END 3 */
}

void LWIP_ApplyUnitConfig(void)
{
  tcpip_callback(apply_unit_config_cb, &gnetif);
}

void LWIP_ApplyDnsConfig(void)
{
  tcpip_callback(apply_dns_cb, &gnetif);
}

#ifdef USE_OBSOLETE_USER_CODE_SECTION_4
/* Kept to help code migration. (See new 4_1, 4_2... sections) */
/* Avoid to use this user section which will become obsolete. */
/* USER CODE BEGIN 4 */
/* USER CODE END 4 */
#endif

/**
  * @brief  Notify the User about the network interface config status
  * @param  netif: the network interface
  * @retval None
  */
static void ethernet_link_status_updated(struct netif *netif)
{
  if (netif_is_up(netif))
  {
/* USER CODE BEGIN 5 */
  /* Runs in the tcpip thread: a blocking tcpip_callback() here could wait on its own mailbox. */
  if (netif_is_link_up(netif) && !ip4_addr_isany_val(*netif_ip4_addr(netif)))
  {
    etharp_gratuitous(netif);
  }
/* USER CODE END 5 */
  }
  else /* netif is down */
  {
/* USER CODE BEGIN 6 */
/* USER CODE END 6 */
  }
}

#if (defined ( __CC_ARM ) || defined (__ARMCC_VERSION))  /* MDK ARM Compiler */
/**
 * Opens a serial device for communication.
 *
 * @param devnum device number
 * @return handle to serial device if successful, NULL otherwise
 */
sio_fd_t sio_open(u8_t devnum)
{
  sio_fd_t sd;

/* USER CODE BEGIN 7 */
  sd = 0; // dummy code
/* USER CODE END 7 */

  return sd;
}

/**
 * Sends a single character to the serial device.
 *
 * @param c character to send
 * @param fd serial device handle
 *
 * @note This function will block until the character can be sent.
 */
void sio_send(u8_t c, sio_fd_t fd)
{
/* USER CODE BEGIN 8 */
/* USER CODE END 8 */
}

/**
 * Reads from the serial device.
 *
 * @param fd serial device handle
 * @param data pointer to data buffer for receiving
 * @param len maximum length (in bytes) of data to receive
 * @return number of bytes actually received - may be 0 if aborted by sio_read_abort
 *
 * @note This function will block until data can be received. The blocking
 * can be cancelled by calling sio_read_abort().
 */
u32_t sio_read(sio_fd_t fd, u8_t *data, u32_t len)
{
  u32_t recved_bytes;

/* USER CODE BEGIN 9 */
  recved_bytes = 0; // dummy code
/* USER CODE END 9 */
  return recved_bytes;
}

/**
 * Tries to read from the serial device. Same as sio_read but returns
 * immediately if no data is available and never blocks.
 *
 * @param fd serial device handle
 * @param data pointer to data buffer for receiving
 * @param len maximum length (in bytes) of data to receive
 * @return number of bytes actually received
 */
u32_t sio_tryread(sio_fd_t fd, u8_t *data, u32_t len)
{
  u32_t recved_bytes;

/* USER CODE BEGIN 10 */
  recved_bytes = 0; // dummy code
/* USER CODE END 10 */
  return recved_bytes;
}
#endif /* MDK ARM Compiler */


/**
 * \file
 *
 * \brief LwIP configuration.
 *
 * Copyright (c) 2015 Atmel Corporation. All rights reserved.
 *
 * \asf_license_start
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice,
 *    this list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice,
 *    this list of conditions and the following disclaimer in the documentation
 *    and/or other materials provided with the distribution.
 *
 * 3. The name of Atmel may not be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *
 * 4. This software may only be redistributed and used in connection with an
 *    Atmel microcontroller product.
 *
 * THIS SOFTWARE IS PROVIDED BY ATMEL "AS IS" AND ANY EXPRESS OR IMPLIED
 * WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NON-INFRINGEMENT ARE
 * EXPRESSLY AND SPECIFICALLY DISCLAIMED. IN NO EVENT SHALL ATMEL BE LIABLE FOR
 * ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS
 * OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT,
 * STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 * \asf_license_stop
 *
 */

#ifndef __LWIPOPTS_H__
#define __LWIPOPTS_H__

#include <ecv_duet3d.h>

/* Include ethernet configuration first */
#include "conf_eth.h"

/*
   -----------------------------------------------
   -------------- LwIP API Support ---------------
   -----------------------------------------------
*/

/**
 * NO_SYS==1: Provides VERY minimal functionality. Otherwise,
 * use lwIP facilities.
 * Uses Raw API only.
 */

#define NO_SYS                		1

/**
 * LWIP_NETIF_STATUS_CALLBACK==1: Support a callback function whenever an interface
 * changes its up/down status (i.e., due to DHCP IP acquisition)
 */
#define LWIP_NETIF_STATUS_CALLBACK	1

/**
 * LWIP_SINGLE_NETIF==1: use a single netif only, so netif_add() must not be called again while it is registered.
 */
#define LWIP_SINGLE_NETIF			1

/**
 * LWIP_RAW==1: Enable application layer to hook into the IP layer itself.
 * Used to implement custom transport protocol (!= than Raw API).
 */
#define LWIP_RAW                  	0

/**
 * SYS_LIGHTWEIGHT_PROT==1: if you want inter-task protection for certain
 * critical regions during buffer allocation, deallocation and memory
 * allocation and deallocation.
 */
#define SYS_LIGHTWEIGHT_PROT        0

/* These are not available when using "NO_SYS" */
#define LWIP_NETCONN            	0
#define LWIP_SOCKET             	0

/* Listeners set SOF_REUSEADDR so that re-binding a port succeeds while TIME_WAIT pcbs of earlier connections still hold it */
#define SO_REUSE					1

/*
   -----------------------------------------------
   ---------- Application layer (altcp) -----------
   -----------------------------------------------
*/

#ifdef MBEDTLS_CONFIG_FILE
# define LWIP_ALTCP              1
# define LWIP_ALTCP_TLS          1
# define LWIP_ALTCP_TLS_MBEDTLS  1
# define ALTCP_MBEDTLS_AUTHMODE                 MBEDTLS_SSL_VERIFY_NONE       /* no client cert auth needed for web server */
# define ALTCP_MBEDTLS_USE_SESSION_TICKETS      1
# define ALTCP_MBEDTLS_SESSION_TICKET_CIPHER    MBEDTLS_CIPHER_AES_128_GCM    /* match our TLS cipher suite */
# if !(defined(__SAME70Q20B__) || defined(__SAME70Q21B__) || defined(__SAMV71Q20B__) || defined(__SAMV71Q21B__))
#  define ALTCP_MBEDTLS_GROUPS              { MBEDTLS_SSL_IANA_TLS_GROUP_SECP256R1, MBEDTLS_SSL_IANA_TLS_GROUP_NONE }	// P-256 is the only curve the PUKCC accelerates
# endif
#else
# define LWIP_ALTCP              0
# define LWIP_ALTCP_TLS          0
#endif

/* Uncomment following line to use DHCP instead of fixed IP */
#define DHCP_USED

#define LWIP_CHKSUM_ALGORITHM		3		// use fastest checksum algorithm (does 8 bytes at a time)

#define CHECKSUM_CHECK_IP			0		// use hardware checking of incoming IP checksums
#define CHECKSUM_CHECK_UDP			0		// use hardware checking of incoming UDP checksums
#define CHECKSUM_CHECK_TCP			0		// use hardware checking of incoming TCP checksums

#define CHECKSUM_GEN_IP				0		// use hardware generation of outgoing IP checksums
#define CHECKSUM_GEN_UDP			0		// use hardware generation of outgoing UDP checksums
#define CHECKSUM_GEN_TCP			0		// use hardware generation of outgoing TCP checksums

#define LWIP_DONT_PROVIDE_BYTEORDER_FUNCTIONS	1
#define lwip_htons(_x)			__builtin_bswap16(_x)
#define lwip_htonl(_x)			__builtin_bswap32(_x)
#define SWAP_BYTES_IN_WORD(_x)	__builtin_bswap16(_x)

/*
   ------------------------------------
   ---------- Memory options ----------
   ------------------------------------
*/

/**
 * MEM_ALIGNMENT: should be set to the alignment of the CPU
 *    4 byte alignment -> #define MEM_ALIGNMENT 4
 *    2 byte alignment -> #define MEM_ALIGNMENT 2
 */
#define MEM_ALIGNMENT           		4

/**
 * MEM_SIZE: the size of the heap memory. If the application will send
 * a lot of data that needs to be copied, this should be set high.
 * We allocate the heap dynamically at the time the network is first enabled so that we can
 * choose the appropriate size depending on whether TLS is required or not.
 * LWIP_RAM_HEAP_POINTER must be set to the allocated buffer before lwip_init() is called.
 */
#if defined(__SAME70Q20B__) || defined(__SAME70Q21B__) || defined(__SAMV71Q20B__) || defined(__SAMV71Q21B__)
# ifdef MBEDTLS_CONFIG_FILE
#define MEM_SIZE_WITH_TLS               49152   // 48KiB - LwIP shares its heap with MbedTls
# endif
#define MEM_SIZE_WITHOUT_TLS            20480
#else
# ifdef MBEDTLS_CONFIG_FILE
#define MEM_SIZE_WITH_TLS               43008   // 42KiB - LwIP shares its heap with MbedTls
# endif
#define MEM_SIZE_WITHOUT_TLS            16384
#endif

// MEM_SIZE is set at runtime via lwipHeapSize (see LwipEthernetInterface.cpp).
// We define a maximum here so that LwIP computes correct internal sizes (e.g. mem_size_t width).
#ifdef MEM_SIZE_WITH_TLS
# define MEM_SIZE                       MEM_SIZE_WITH_TLS
#else
# define MEM_SIZE                       MEM_SIZE_WITHOUT_TLS
#endif

// The heap is allocated dynamically in LwipEthernetInterface.cpp before lwip_init() is called.
// This suppresses the static ram_heap[] BSS array that would otherwise always consume MEM_SIZE bytes.
extern void *lwipRamHeap;
#define LWIP_RAM_HEAP_POINTER           lwipRamHeap

/**
 * MEMP_NUM_UDP_PCB: the number of UDP protocol control blocks. One
 * per active UDP "connection".
 * (requires the LWIP_UDP option)
 * DHCP, mDNS and NetBIOS hold one each for good; the SAME70 boards need a fourth for multicast discovery
 */
#if defined(__SAME70Q20B__) || defined(__SAME70Q21B__) || defined(__SAMV71Q20B__) || defined(__SAMV71Q21B__)
#define MEMP_NUM_UDP_PCB                4
#else
#define MEMP_NUM_UDP_PCB                3
#endif

/**
 * MEMP_NUM_TCP_PCB: the number of simultaneously active TCP connections.
 * (requires the LWIP_TCP option)
 */
#if defined(__SAME70Q20B__) || defined(__SAME70Q21B__) || defined(__SAMV71Q20B__) || defined(__SAMV71Q21B__)
# define MEMP_NUM_TCP_PCB				10
#else
# define MEMP_NUM_TCP_PCB				9
#endif

/**
 * MEMP_NUM_ALTCP_PCB: the number of simultaneously active ALTCP wrapper PCBs.
 *
 * When TLS is enabled, each TLS endpoint can consume more than one ALTCP PCB
 * (wrapper + inner TCP layer), so this must be larger than MEMP_NUM_TCP_PCB
 * to avoid allocation failures when opening FTPS data ports. This has a direct
 * impact on LwIP heap memory if TLS is used
 */
#ifdef MBEDTLS_CONFIG_FILE
# define MEMP_NUM_ALTCP_PCB			(MEMP_NUM_TCP_PCB * 2)
#else
# define MEMP_NUM_ALTCP_PCB			MEMP_NUM_TCP_PCB
#endif

/**
 * MEMP_NUM_TCP_PCB_LISTEN: the number of listening TCP connections.
 * (requires the LWIP_TCP option)
 */
#if defined(__SAME70Q20B__) || defined(__SAME70Q21B__) || defined(__SAMV71Q20B__) || defined(__SAMV71Q21B__)
# define MEMP_NUM_TCP_PCB_LISTEN		10
#else
# define MEMP_NUM_TCP_PCB_LISTEN		7
#endif

/**
 * MEMP_NUM_TCP_SEG: the number of simultaneously queued TCP segments.
 * (requires the LWIP_TCP option)
 */
#define MEMP_NUM_TCP_SEG				10

/**
 * MEMP_NUM_REASSDATA: the number of IP packets simultaneously queued for
 * reassembly (whole packets, not fragments!)
 */
/**
 * MEMP_NUM_SYS_TIMEOUT: the default (LWIP_NUM_SYS_TIMEOUT_INTERNAL) only
 * covers the cyclic timers.  mDNS probing, MQTT, and SNTP allocate dynamic
 * timeouts on top of that, so add headroom.
 */
#define MEMP_NUM_SYS_TIMEOUT			(LWIP_NUM_SYS_TIMEOUT_INTERNAL + 4)

#define MEMP_NUM_REASSDATA              5

/**
 * MEMP_NUM_FRAG_PBUF: the number of IP fragments simultaneously sent
 * (fragments, not whole packets!).
 * This is only used with IP_FRAG_USES_STATIC_BUF==0 and
 * LWIP_NETIF_TX_SINGLE_PBUF==0 and only has to be > 1 with DMA-enabled MACs
 * where the packet is not yet sent when netif->output returns.
 */
#define MEMP_NUM_FRAG_PBUF              6

/**
 * MEMP_NUM_PBUF: the number of memp struct pbufs (used for PBUF_ROM and PBUF_REF).
 * If the application sends a lot of data out of ROM (or other static memory),
 * this should be set high.
 */
#define MEMP_NUM_PBUF                   4

/**
 * MEMP_NUM_NETBUF: the number of struct netbufs.
 * (only needed if you use the sequential API, like api_lib.c)
 */
#define MEMP_NUM_NETBUF                 0

/**
 * MEMP_NUM_NETCONN: the number of struct netconns.
 * (only needed if you use the sequential API, like api_lib.c)
 */
#define MEMP_NUM_NETCONN                0

/**
 * PBUF_POOL_SIZE: the number of buffers in the pbuf pool. Needs to be enough for IP packet reassembly.
 */
// When SBC mode is enabled on the SAME70 we allocate the SBC transfer buffers from the PBUF pool memory.
// This means that the PBUF pool must be large enough to accommodate those buffers, which currently need 16384 bytes.
// The non-cached RAM size is set in file Cache.cpp in project CoreN2G. Currently it is set to 72kb.
#define PBUF_POOL_SIZE                  (GMAC_RX_BUFFERS + GMAC_TX_BUFFERS + 4)

/**
 * PBUF_POOL_BUFSIZE: the size of each pbuf in the pbuf pool.
 */
#define PBUF_POOL_BUFSIZE               GMAC_FRAME_LENGTH_MAX

/*
   ----------------------------------
   ---------- DHCP options ----------
   ----------------------------------
*/

#if defined(DHCP_USED)
/**
 * LWIP_DHCP==1: Enable DHCP module.
 */
#define LWIP_DHCP               1

/**
 * LWIP_DHCP_DOES_ACD_CHECK==0: Bind the interface as soon as the DHCP ACK arrives.
 * With ACD enabled, dhcp_bind() is deferred until a full RFC 5227 address conflict detection pass
 * (probe + announce) completes, which adds several seconds of delay before the interface gets its
 * IP address on every boot. The DHCP server already owns the lease pool, so conflict detection on
 * a leased address buys us nothing here - skip it for faster network availability.
 */
#define LWIP_DHCP_DOES_ACD_CHECK    0
#endif

/* --------- IGMP options ---------- */
#define LWIP_IGMP                   1
#define LWIP_MDNS_RESPONDER         1
#define LWIP_MDNS_SEARCH            0		// defaults to 1; we never search, and the client response parser has the overflow of CVE-2026-112062
#define LWIP_NUM_NETIF_CLIENT_DATA  (LWIP_MDNS_RESPONDER)

extern uint32_t random32(void) noexcept;
#define LWIP_RAND					random32


/*
   ---------------------------------
   ---------- UDP options ----------
   ---------------------------------
*/

/**
 * LWIP_UDP==1: Turn on UDP.
 */
#define LWIP_UDP                1

/*
   ---------------------------------
   ---------- TCP options ----------
   ---------------------------------
*/

/**
 * LWIP_TCP==1: Turn on TCP.
 */
#define LWIP_TCP                1

/**
 * TCP_MSS: The maximum segment size controls the maximum amount of
 * payload bytes per packet. For maximum throughput, set this as
 * high as possible for your network (i.e. 1460 bytes for standard
 * ethernet).
 * For the receive side, this MSS is advertised to the remote side
 * when opening a connection. For the transmit size, this MSS sets
 * an upper limit on the MSS advertised by the remote host.
 */
#define TCP_MSS                 1460

/**
 * TCP_WND: The size of a TCP window.  This must be at least
 * (2 * TCP_MSS) for things to work well
 */
#define TCP_WND                 (4 * TCP_MSS)

/**
 * TCP_SND_BUF: TCP sender buffer space (bytes).
 * To achieve good performance, this should be at least 2 * TCP_MSS.
 */
#define TCP_SND_BUF             (2 * TCP_MSS)

/**
 * TCP_SND_QUEUELEN: TCP sender buffer space (pbufs). This must be at least
 * as much as (2 * TCP_SND_BUF/TCP_MSS) for things to work.
 */
#define TCP_SND_QUEUELEN        ((4 * (TCP_SND_BUF) + (TCP_MSS - 1))/(TCP_MSS))

/*
   ------------------------------------------------
   ---------- Network Interfaces options ----------
   ------------------------------------------------
*/
/**
 * @defgroup lwip_opts_netif NETIF
 * @ingroup lwip_opts
 * @{
 */
/**
 * LWIP_NETIF_HOSTNAME==1: use DHCP_OPTION_HOSTNAME with netif's hostname
 * field.
 */
#define LWIP_NETIF_HOSTNAME             1

/** The maximum number of services per netif */
#define MDNS_MAX_SERVICES               5		// increased from 4 to 5 to include _duet_discovery service


/*
   ------------------------------------
   ---------- Thread options ----------
   ------------------------------------
*/

#define FreeRtosIdlePriority	0

/** The stack sizes allocated to the netif stack: (256 * 4) = 1048 bytes. */
#define netifINTERFACE_TASK_STACK_SIZE    256

/** The priority of the netif stack. */
#define netifINTERFACE_TASK_PRIORITY      (FreeRtosIdlePriority + 4)		//TODO adjust

/** The stack sizes allocated to the TCPIP stack: (256 * 4) = 1048 bytes. */
#define TCPIP_THREAD_STACKSIZE            256

/** The priority of the TCPIP stack. */
#define TCPIP_THREAD_PRIO                 (FreeRtosIdlePriority + 5)		//TODO adjust

/** The mailbox size for the tcpip thread messages */
#define TCPIP_MBOX_SIZE                   16
#define DEFAULT_ACCEPTMBOX_SIZE           16
#define DEFAULT_RAW_RECVMBOX_SIZE         16
#define DEFAULT_TCP_RECVMBOX_SIZE         16

/*
   ----------------------------------------
   ---------- Statistics options ----------
   ----------------------------------------
*/

//#define LWIP_DEBUG

/**
 * LWIP_STATS==1: Enable statistics collection in lwip_stats.
 * LWIP_STATS_DISPLAY==1: Compile in the statistics output functions.
 * stats_display() prints nothing without LWIP_DEBUG, so there is no point collecting them then.
 */
#ifdef LWIP_DEBUG
# define LWIP_STATS                       1
# define LWIP_STATS_DISPLAY               1
#else
# define LWIP_STATS                       0
#endif

/**
 * LWIP_STATS_LARGE==1: Use 32 bits counter instead of 16.
 */
#define LWIP_STATS_LARGE                  0

#if LWIP_STATS
#define LINK_STATS                        1
#define IP_STATS                          1
#define IPFRAG_STATS                      1
#define ICMP_STATS                        1
#define IGMP_STATS                        1
#define UDP_STATS                         1
#define TCP_STATS                         1
#define MEM_STATS                         1
#define MEMP_STATS                        1
#define SYS_STATS                         1
#define ETHARP_STATS                      1
#endif

/*
   ---------------------------------------
   ---------- Debugging options ----------
   ---------------------------------------
*/

#define LWIP_NOASSERT					0

#define LWIP_DBG_MIN_LEVEL              LWIP_DBG_LEVEL_ALL
#define LWIP_DBG_TYPES_ON               LWIP_DBG_ON

#define ETHARP_DEBUG                    LWIP_DBG_OFF
#define NETIF_DEBUG                     LWIP_DBG_OFF
#define PBUF_DEBUG                      LWIP_DBG_OFF
#define API_LIB_DEBUG                   LWIP_DBG_OFF
#define API_MSG_DEBUG                   LWIP_DBG_OFF
#define SOCKETS_DEBUG                   LWIP_DBG_OFF
#define ICMP_DEBUG                      LWIP_DBG_OFF
#define IGMP_DEBUG                      LWIP_DBG_OFF
#define INET_DEBUG                      LWIP_DBG_OFF
#define IP_DEBUG                        LWIP_DBG_OFF
#define IP_REASS_DEBUG                  LWIP_DBG_OFF
#define RAW_DEBUG                       LWIP_DBG_OFF
#define MEM_DEBUG                       LWIP_DBG_OFF
#define MEMP_DEBUG                      LWIP_DBG_OFF
#define SYS_DEBUG                       LWIP_DBG_OFF
#define TIMERS_DEBUG                    LWIP_DBG_OFF
#define TCP_DEBUG                       LWIP_DBG_OFF
#define TCP_INPUT_DEBUG                 LWIP_DBG_OFF
#define TCP_FR_DEBUG                    LWIP_DBG_OFF
#define TCP_RTO_DEBUG                   LWIP_DBG_OFF
#define TCP_CWND_DEBUG                  LWIP_DBG_OFF
#define TCP_WND_DEBUG                   LWIP_DBG_OFF
#define TCP_OUTPUT_DEBUG                LWIP_DBG_OFF
#define TCP_RST_DEBUG                   LWIP_DBG_OFF
#define TCP_QLEN_DEBUG                  LWIP_DBG_OFF
#define UDP_DEBUG                       LWIP_DBG_OFF
#define TCPIP_DEBUG                     LWIP_DBG_OFF
#define PPP_DEBUG                       LWIP_DBG_OFF
#define SLIP_DEBUG                      LWIP_DBG_OFF
#define DHCP_DEBUG                      LWIP_DBG_OFF
#define AUTOIP_DEBUG                    LWIP_DBG_OFF
#define SNMP_MSG_DEBUG                  LWIP_DBG_OFF
#define SNMP_MIB_DEBUG                  LWIP_DBG_OFF
#define DNS_DEBUG                       LWIP_DBG_OFF

// \note For a list of all possible lwIP configurations, check http://lwip.wikia.com/wiki/Lwipopts.h

#endif /* __LWIPOPTS_H__ */

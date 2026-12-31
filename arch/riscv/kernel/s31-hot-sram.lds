/* SPDX-License-Identifier: GPL-2.0-only */
/* Used only for the relocatable vmlinux.o link when CONFIG_ESP32S31_HOT_SRAM=y. */
SECTIONS {
	.s31_hot_sram.text : {
		/* Hot SoftMAC Wi-Fi data path (cold probe/config/scan/AP stay in Flash XIP) */
		*drivers/net/wireless/espressif/esp32s31_softmac.o(
			.text.sm_napi_poll .text.sm_aux .text.sm_submit_queued
			.text.sm_tx .text.sm_napi_status
			.text.sm_prepare_status .text.sm_alloc_rx_skb .text.sm_status
			.text.sm_schedule_rx_locked .text.sm_rx_kick .text.sm_rx_mark_ready
			.text.sm_tx_retire_locked .text.sm_tx_batch_ready_locked
			.text.sm_can_aggregate .text.sm_tx_drain_failed .text.sm_timer
			.text.sm_arm_deadline_locked .text.sm_idle_deadline_locked
			.text.sm_wake_txq .text.sm_tx_ba_action_locked)
		/* Hot S-mode radio IRQ, RX/TX copy, and work dispatch */
		*drivers/platform/esp32s31-radio-smode.o(
			.text.s31_radio_workfn .text.s31_managed_dispatch_entry
			.text.s31_radio_sync_one_irq .text.s31_radio_wifi_receive_aux
			.text.s31_radio_sync_shared_irq .text.s31_radio_hardirq
			.text.s31_tx_copy_checksum_part
			.text.esp32s31_radio_softmac_send_skb .text.s31_radio_softmac_tx_copy
			.text.s31_radio_blob_run_pending_isrs
			.text.s31_radio_shared_irq_reconcile .text.s31_idf_alloc
			.text.__wrap_heap_caps_free .text.__wrap_heap_caps_malloc
			.text.__wrap_malloc .text.__wrap_free)
		/* Hot RTOS shim entry/exit, direct ISR/softirq, and queue/wait paths */
		*drivers/platform/esp32s31-radio-rtos.o(
			.text.s31_linux_sync_owner .text.s31_native_object_on_kernel_stack
			.text.s31_wait_on_kernel_stack .text.s31_sync_owner_operation
			.text.s31_linux_blob_enter .text.s31_linux_blob_run_direct_softirq
			.text.s31_linux_blob_run_direct_isr .text.s31_linux_queue_wait
			.text.s31_linux_blob_leave .text.s31_task_native_linux_call
			.text.s31_native_mutex_owner_op* .text.s31_linux_critical_suspend
			.text.s31_linux_dispatch_wait .text.s31_native_object_call
			.text.s31_blob_fpu_begin .text.s31_wait_until_loop
			.text.s31_payload_run .text.s31_blob_fp_context_switch
			.text.s31_blob_set_active)
		/* Hottest mac80211, TCP, GRO, netdev, and checksum inner loops */
		*net/mac80211/rx.o(.text.ieee80211_rx_napi .text.ieee80211_rx_list
			.text.ieee80211_invoke_fast_rx .text.ieee80211_rx_h_decrypt)
		*net/mac80211/tx.o(.text.ieee80211_tx_dequeue .text.ieee80211_xmit)
		*net/mac80211/wpa.o(.text.ieee80211_crypto_ccmp_decrypt
			.text.ieee80211_crypto_ccmp_encrypt)
		*net/ipv4/tcp_input.o(.text.tcp_rcv_established .text.tcp_ack
			.text.tcp_data_queue)
		*net/ipv4/tcp_ipv4.o(.text.tcp_v4_rcv)
		*net/ipv4/tcp_output.o(.text.tcp_write_xmit .text.__tcp_transmit_skb)
		*net/ipv4/tcp.o(.text.tcp_sendmsg_locked .text.tcp_recvmsg_locked)
		*net/core/gro.o(.text.dev_gro_receive .text.napi_gro_receive)
		*net/core/dev.o(.text.__netif_receive_skb_core* .text.__netif_receive_skb_list_core)
		*net/core/datagram.o(.text.csum_and_copy_to_iter)
		*net/core/skbuff.o(.text.csum_and_copy_from_iter_full)
		*net/mac80211/status.o(.text.ieee80211_tx_status_ext)
		*net/ipv4/ip_input.o(.text.ip_rcv_core* .text.ip_rcv_finish_core)
		*arch/riscv/lib/csum.o(.text .text.*)
		*lib/checksum.o(.text .text.*)
	}
}

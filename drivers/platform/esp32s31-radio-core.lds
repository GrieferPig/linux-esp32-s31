/* SPDX-License-Identifier: GPL-2.0-only */
/* Preserve the versioned Linux client API while pruning unused IDF sections. */
SECTIONS
{
	/* The composite link uses --gc-sections.  Keep every parameter record and
	 * its description, including parameters declared outside the module entry
	 * translation unit. */
	/* Fault recovery metadata must survive the composite garbage collection. */
	__ex_table : { KEEP(*(__ex_table)) }
	__bug_table : { KEEP(*(__bug_table)) }
	__param : { KEEP(*(__param)) }
	.modinfo : { KEEP(*(.modinfo)) }
	.init.text : { KEEP(*(.init.text)) KEEP(*(.init.text.*)) }
	.exit.text : { KEEP(*(.exit.text)) KEEP(*(.exit.text.*)) }
	.init.data : { KEEP(*(.init.data)) KEEP(*(.init.data.*)) }
	.exit.data : { KEEP(*(.exit.data)) KEEP(*(.exit.data.*)) }
	.export_symbol : { KEEP(*(.export_symbol)) }
	/* The module loader initializes static SRCU domains through this table. */
	___srcu_struct_ptrs : { KEEP(*(___srcu_struct_ptrs)) }
	.rodata.s31_fw_imports : {
		KEEP(*(.rodata.s31_fw_imports))
		KEEP(*(.rodata.s31_fw_import_names))
	}
}

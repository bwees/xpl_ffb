<script lang="ts">
	import { ONE } from '$lib/protocol';

	let { label, value }: { label: string; value: number } = $props();

	const share = $derived(Math.max(-1, Math.min(1, value / ONE)));
</script>

<div class="grid grid-cols-[5.5rem_1fr_3rem] items-center gap-2">
	<span class="text-muted-foreground">{label}</span>
	<div class="relative h-2 overflow-hidden rounded-full bg-muted">
		<div
			class="absolute inset-y-0 bg-primary"
			style:left="{50 + Math.min(share, 0) * 50}%"
			style:width="{Math.abs(share) * 50}%"
		></div>
		<div class="absolute inset-y-0 left-1/2 w-px bg-foreground/40"></div>
	</div>
	<span class="text-right tabular-nums">{Math.round((value / ONE) * 100)}%</span>
</div>

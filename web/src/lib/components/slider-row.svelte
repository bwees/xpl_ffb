<script lang="ts">
	import { Slider } from './ui/slider';

	type Props = {
		label: string;
		min: number;
		max: number;
		unit: string;
		value?: number;
		disabled: boolean;
		onchange: (value: number) => void;
	};

	let { label, min, max, unit, value, disabled, onchange }: Props = $props();
</script>

<div class="grid grid-cols-[6rem_1fr_3.25rem] items-center gap-2">
	<span class="text-muted-foreground">{label}</span>
	<Slider
		type="single"
		class="pointer-coarse:py-2"
		aria-label={label}
		{min}
		{max}
		{disabled}
		bind:value={() => value ?? min, onchange}
	/>
	<span class="text-right tabular-nums">{value ?? '—'}{unit}</span>
</div>

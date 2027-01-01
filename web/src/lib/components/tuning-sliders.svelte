<script lang="ts">
	import type { AxisTuning, Flight } from '$lib/flight.svelte';
	import SliderRow from './slider-row.svelte';

	let { flight, axis }: { flight: Flight; axis: number } = $props();

	const ROWS: { key: keyof AxisTuning; label: string; max: number }[] = [
		{ key: 'springParked', label: 'Spring parked', max: 200 },
		{ key: 'springCruise', label: 'Spring cruise', max: 400 },
		{ key: 'centreForce', label: 'Centre force', max: 30 },
		{ key: 'damping', label: 'Damping', max: 50 },
		{ key: 'friction', label: 'Friction', max: 50 },
		{ key: 'trim', label: 'Trim travel', max: 100 }
	];

	const tuning = $derived(flight.axis(axis));
</script>

{#each ROWS as { key, ...row } (key)}
	<SliderRow
		{...row}
		min={0}
		unit="%"
		disabled={!tuning}
		value={tuning?.[key]}
		onchange={(value) => flight.changeAxis(axis, key, value)}
	/>
{/each}

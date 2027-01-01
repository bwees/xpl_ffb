<script lang="ts">
	import type { EffectSliders, Stick } from '$lib/stick.svelte';
	import SliderRow from './slider-row.svelte';

	let { stick, axis }: { stick: Stick; axis: number } = $props();

	type Row = { key: keyof EffectSliders; label: string; min: number; max: number; unit: string };

	const ROWS: Row[] = [
		{ key: 'stiffness', label: 'Stiffness', min: 0, max: 200, unit: '%' },
		{ key: 'centre', label: 'Centre', min: -100, max: 100, unit: '%' },
		{ key: 'centreForce', label: 'Centre force', min: 0, max: 30, unit: '%' },
		{ key: 'damping', label: 'Damping', min: 0, max: 50, unit: '%' },
		{ key: 'friction', label: 'Friction', min: 0, max: 50, unit: '%' },
		{ key: 'constantTorque', label: 'Constant', min: -100, max: 100, unit: '%' },
		{ key: 'shakeAmplitude', label: 'Shake', min: 0, max: 50, unit: '%' },
		{ key: 'shakeHertz', label: 'Shake rate', min: 1, max: 50, unit: ' Hz' }
	];
</script>

{#each ROWS as { key, ...row } (key)}
	<SliderRow
		{...row}
		disabled={!stick.info?.axes[axis].hasMotor}
		value={stick.effects[axis][key]}
		onchange={(value) => stick.changeEffect(axis, key, value)}
	/>
{/each}

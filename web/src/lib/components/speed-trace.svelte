<script lang="ts">
	let { trace, lowest, highest }: { trace: number[]; lowest: number; highest: number } = $props();

	const WIDTH = 200;
	const HEIGHT = 64;
	const MARGIN = 2;

	const yOf = (speed: number) =>
		HEIGHT - MARGIN - ((speed - lowest) / (highest - lowest)) * (HEIGHT - 2 * MARGIN);
	const points = $derived(
		trace.map(
			(speed, i) => `${((i / (trace.length - 1)) * WIDTH).toFixed(1)},${yOf(speed).toFixed(1)}`
		)
	);
</script>

<svg
	viewBox="0 0 {WIDTH} {HEIGHT}"
	preserveAspectRatio="none"
	class="h-16 w-full overflow-visible"
	aria-hidden="true"
>
	<line
		x2={WIDTH}
		y1={yOf(1)}
		y2={yOf(1)}
		class="stroke-muted-foreground"
		stroke-dasharray="6 4"
		vector-effect="non-scaling-stroke"
	/>
	<polyline
		points={points.join(' ')}
		class="fill-none stroke-primary"
		stroke-width="2"
		stroke-linejoin="round"
		vector-effect="non-scaling-stroke"
	/>
</svg>

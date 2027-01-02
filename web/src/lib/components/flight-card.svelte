<script lang="ts">
	import type { AircraftTuning, Flight } from '$lib/flight.svelte';
	import ImportProfileButton from './import-profile-button.svelte';
	import SliderRow from './slider-row.svelte';
	import { Badge } from './ui/badge';
	import * as Card from './ui/card';

	let { flight }: { flight: Flight } = $props();

	type Row = {
		key: keyof AircraftTuning;
		label: string;
		min: number;
		max: number;
		unit: string;
	};

	const ROWS: Row[] = [
		{ key: 'cruiseKnots', label: 'Cruise speed', min: 40, max: 500, unit: ' kt' },
		{ key: 'forcePerG', label: 'Force per G', min: 0, max: 50, unit: '%' },
		{ key: 'stallShake', label: 'Stall shake', min: 0, max: 50, unit: '%' },
		{ key: 'groundRumble', label: 'Rumble', min: 0, max: 50, unit: '%' }
	];

	const live = $derived(flight.data?.isLive ? flight.data : undefined);
	const readings = $derived([
		{ label: 'Airspeed', value: live?.indicatedKnots.toFixed(0), unit: 'kt' },
		{ label: 'Load', value: live?.normalG.toFixed(1), unit: 'G' },
		{ label: 'Pitch trim', value: live && (live.elevatorTrim * 100).toFixed(0), unit: '%' }
	]);
</script>

<Card.Root size="sm">
	<Card.Header>
		<Card.Title>Flight</Card.Title>
		<Card.Action class="flex items-center gap-2">
			<Badge variant="outline">{live ? 'Live' : 'No data'}</Badge>
			<ImportProfileButton {flight} />
		</Card.Action>
	</Card.Header>
	<Card.Content class="space-y-2.5">
		<dl class="grid grid-cols-3 gap-2 border-b pb-3">
			{#each readings as { label, value, unit } (label)}
				<div>
					<dt class="text-muted-foreground">{label}</dt>
					<dd class="text-lg font-medium tabular-nums">{value ?? '—'} {unit}</dd>
				</div>
			{/each}
		</dl>
		{#each ROWS as { key, ...row } (key)}
			<SliderRow
				{...row}
				disabled={!flight.tuning}
				value={flight.tuning?.[key]}
				onchange={(value) => flight.change(key, value)}
			/>
		{/each}
	</Card.Content>
</Card.Root>

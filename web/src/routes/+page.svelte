<script lang="ts">
	import AxisCard from '$lib/components/axis-card.svelte';
	import ButtonsCard from '$lib/components/buttons-card.svelte';
	import ControlBar from '$lib/components/control-bar.svelte';
	import EffectSliders from '$lib/components/effect-sliders.svelte';
	import FlightCard from '$lib/components/flight-card.svelte';
	import SettingsCard from '$lib/components/settings-card.svelte';
	import TuningSliders from '$lib/components/tuning-sliders.svelte';
	import { Flight } from '$lib/flight.svelte';
	import { AXES } from '$lib/protocol';
	import { SocketLink, WebHidLink } from '$lib/stick-link';
	import { Stick } from '$lib/stick.svelte';
	import { onMount } from 'svelte';

	const isInPlugin = import.meta.env.MODE === 'plugin';
	const stick = new Stick(isInPlugin ? new SocketLink() : new WebHidLink());
	const flight = isInPlugin ? new Flight() : undefined;

	onMount(() => stick.listen());
	onMount(() => flight?.listen());
</script>

<ControlBar {stick} hasEffects={!flight} />
<main class="mx-auto grid max-w-6xl items-start gap-4 p-4 md:grid-cols-2 lg:grid-cols-3">
	{#if !stick.isSupported}
		<p class="text-destructive md:order-last md:col-span-2 lg:col-span-3">
			This browser has no WebHID. Use a Chromium browser.
		</p>
	{/if}
	{#each AXES as axisName, axis (axisName)}
		<AxisCard {stick} {axis}>
			{#if flight}
				<TuningSliders {flight} {axis} />
			{:else}
				<EffectSliders {stick} {axis} />
			{/if}
		</AxisCard>
	{/each}
	{#if flight}
		<div class="md:col-span-2"><FlightCard {flight} /></div>
	{/if}
	<div class="md:col-span-2 lg:col-span-1 lg:col-start-3 lg:row-span-3 lg:row-start-1">
		<ButtonsCard {stick} />
	</div>
	<div class="md:col-span-2"><SettingsCard {stick} /></div>
</main>

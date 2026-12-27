<script lang="ts">
	import { AutoTune, type TuningResult, type Version } from '$lib/auto-tune.svelte';
	import { StickState } from '$lib/protocol';
	import type { Ripple } from '$lib/motor-tuning';
	import type { Stick } from '$lib/stick.svelte';
	import SpeedTrace from './speed-trace.svelte';
	import * as AlertDialog from './ui/alert-dialog';
	import { Button, buttonVariants } from './ui/button';
	import { Progress } from './ui/progress';
	import * as ToggleGroup from './ui/toggle-group';

	let { stick }: { stick: Stick } = $props();

	// svelte-ignore state_referenced_locally
	const tune = new AutoTune(stick);

	const largestRipple = (ripples: Ripple[]) =>
		Math.max(...ripples.flatMap(({ constant, withTorque }) => [...constant, ...withTorque]));

	const VERSIONS: { version: Version; label: string }[] = [
		{ version: 'before', label: 'Before' },
		{ version: 'after', label: 'After' }
	];
	const ROWS: { label: string; unit: string; value: (result: TuningResult) => number }[] = [
		{ label: 'Roughness', unit: '%', value: ({ roughness }) => roughness * 100 },
		{ label: 'Drag', unit: 'mV/rps', value: ({ drag }) => drag },
		{ label: 'Dead time', unit: 'ns', value: ({ deadTime }) => deadTime },
		{ label: 'Ripple', unit: 'mV', value: ({ ripples }) => largestRipple(ripples) },
		{ label: 'Back-EMF', unit: 'mV/rps', value: ({ backEmf }) => backEmf }
	];

	const speeds = $derived(VERSIONS.flatMap(({ version }) => tune.results?.[version].trace ?? []));
	const range = $derived({ lowest: Math.min(0, ...speeds), highest: Math.max(1, ...speeds) });

	const close = () => {
		if (tune.phase === 'measuring') tune.stop();
		else if (tune.phase === 'review') tune.discard();
		else tune.phase = 'closed';
	};
</script>

<AlertDialog.Root
	bind:open={() => tune.phase !== 'closed', (open) => (open ? tune.open() : close())}
>
	<AlertDialog.Trigger
		class={buttonVariants({ size: 'sm', variant: 'outline' })}
		disabled={stick.state?.state !== StickState.Active}
	>
		Auto tune
	</AlertDialog.Trigger>
	<AlertDialog.Content>
		{#if tune.phase === 'ready'}
			<AlertDialog.Header>
				<AlertDialog.Title>Auto tune?</AlertDialog.Title>
				<AlertDialog.Description>
					The stick moves by itself for about 2 minutes. Do not touch it, and keep the motor supply
					switch in reach.
				</AlertDialog.Description>
			</AlertDialog.Header>
			<AlertDialog.Footer>
				<Button variant="outline" onclick={close}>Cancel</Button>
				<Button onclick={tune.measure}>Auto tune</Button>
			</AlertDialog.Footer>
		{:else if tune.phase === 'measuring'}
			<AlertDialog.Header>
				<AlertDialog.Title>Auto tune</AlertDialog.Title>
			</AlertDialog.Header>
			<Progress value={tune.progress} />
			<AlertDialog.Footer>
				<Button variant="destructive" onclick={tune.stop}>Stop</Button>
			</AlertDialog.Footer>
		{:else if tune.results}
			{const results = $derived(tune.results)}
			<AlertDialog.Header>
				<AlertDialog.Title>Auto tune</AlertDialog.Title>
			</AlertDialog.Header>
			<div class="grid grid-cols-[auto_1fr_1fr] items-center gap-x-4 gap-y-2 text-sm tabular-nums">
				<ToggleGroup.Root
					type="single"
					variant="outline"
					class="col-span-2 col-start-2 grid w-full grid-cols-2"
					bind:value={() => tune.live, (version) => version && tune.compare(version as Version)}
				>
					{#each VERSIONS as { version, label } (version)}
						<ToggleGroup.Item value={version}>{label}</ToggleGroup.Item>
					{/each}
				</ToggleGroup.Root>
				<span>Speed</span>
				{#each VERSIONS as { version } (version)}
					<SpeedTrace trace={results[version].trace} {...range} />
				{/each}
				{#each ROWS as { label, unit, value } (label)}
					<span>{label} <span class="text-muted-foreground">{unit}</span></span>
					{#each VERSIONS as { version } (version)}
						<span class="text-right">{Math.round(value(results[version]))}</span>
					{/each}
				{/each}
			</div>
			<AlertDialog.Footer>
				<Button variant="outline" onclick={tune.discard}>Discard</Button>
				<Button disabled={!tune.isBetter} onclick={tune.approve}>Approve</Button>
			</AlertDialog.Footer>
		{/if}
	</AlertDialog.Content>
</AlertDialog.Root>

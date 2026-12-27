<script lang="ts">
	import { FAULT_NAMES, STATE_NAMES, StickState } from '$lib/protocol';
	import type { Stick } from '$lib/stick.svelte';
	import * as AlertDialog from './ui/alert-dialog';
	import { Badge } from './ui/badge';
	import { Button, buttonVariants } from './ui/button';
	import { Label } from './ui/label';
	import { Switch } from './ui/switch';

	let { stick, hasEffects }: { stick: Stick; hasEffects: boolean } = $props();

	let asksToCalibrate = $state(false);

	const calibrate = () => {
		asksToCalibrate = false;
		stick.calibrate();
	};

	const hasFault = $derived(stick.state?.state === StickState.Fault);
	const status = $derived.by(() => {
		if (!stick.state) return 'Not connected';
		return hasFault ? FAULT_NAMES[stick.state.fault] : STATE_NAMES[stick.state.state];
	});
	const cannotStart = $derived(!stick.isConnected || stick.isEnergised);
</script>

<header class="sticky top-0 z-10 border-b bg-background">
	<div class="mx-auto flex max-w-6xl flex-wrap items-center gap-2 px-4 py-3">
		<h1 class="font-semibold">xpl_ffb</h1>
		<Badge variant={hasFault ? 'destructive' : 'secondary'}>{status}</Badge>
		<span class="ml-auto text-xs text-muted-foreground tabular-nums sm:mr-2">
			{stick.state?.longestTickMicroseconds ?? '—'} µs · {stick.state?.lateTicks ?? '—'} late
		</span>
		<div class="flex w-full items-center gap-2 sm:w-auto">
			{#if stick.connect}
				<Button
					size="sm"
					variant="outline"
					disabled={!stick.isSupported || stick.isConnected}
					onclick={stick.connect}
				>
					Connect
				</Button>
			{/if}
			<AlertDialog.Root bind:open={asksToCalibrate}>
				<AlertDialog.Trigger
					class={buttonVariants({ size: 'sm', variant: 'outline' })}
					disabled={cannotStart}
				>
					Calibrate
				</AlertDialog.Trigger>
				<AlertDialog.Content>
					<AlertDialog.Header>
						<AlertDialog.Title>Calibrate?</AlertDialog.Title>
						<AlertDialog.Description>
							The stick moves to its end stops. Hold it near the centre, and keep the motor supply
							switch in reach.
						</AlertDialog.Description>
					</AlertDialog.Header>
					<AlertDialog.Footer>
						<AlertDialog.Cancel>Cancel</AlertDialog.Cancel>
						<AlertDialog.Action onclick={calibrate}>Calibrate</AlertDialog.Action>
					</AlertDialog.Footer>
				</AlertDialog.Content>
			</AlertDialog.Root>
			<Button size="sm" variant="outline" disabled={cannotStart} onclick={stick.start}>
				Start
			</Button>
			<Button
				size="sm"
				variant="destructive"
				class="ml-auto sm:ml-0"
				disabled={!stick.isConnected}
				onclick={stick.stop}
			>
				Stop
			</Button>
		</div>
		{#if hasEffects}
			<div class="flex items-center gap-2">
				<Switch id="effects" disabled={!stick.isConnected} bind:checked={stick.sendsEffects} />
				<Label for="effects">Effects</Label>
			</div>
		{/if}
	</div>
</header>

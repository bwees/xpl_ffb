<script lang="ts">
	import { AXES } from '$lib/protocol';
	import type { Stick } from '$lib/stick.svelte';
	import type { Snippet } from 'svelte';
	import CentredBar from './centred-bar.svelte';
	import { Badge } from './ui/badge';
	import * as Card from './ui/card';

	let { stick, axis, children }: { stick: Stick; axis: number; children: Snippet } = $props();

	const live = $derived(stick.state?.axes[axis]);
	const info = $derived(stick.info?.axes[axis]);
	const status = $derived.by(() => {
		if (!info) return '—';
		if (!info.hasMotor) return 'No motor';
		if (!info.isCalibrated) return 'Not calibrated';
		return `±${(info.halfTravelCentidegrees / 100).toFixed(1)}°`;
	});
</script>

<Card.Root size="sm">
	<Card.Header>
		<Card.Title>{AXES[axis]}</Card.Title>
		<Card.Action><Badge variant="outline">{status}</Badge></Card.Action>
	</Card.Header>
	<Card.Content class="space-y-2.5">
		<CentredBar label="Position" value={live?.position ?? 0} />
		<CentredBar label="Torque" value={live?.torque ?? 0} />
		<div class="flex justify-between border-b pb-3 text-muted-foreground tabular-nums">
			<span>Encoder {live?.rawEncoder ?? '—'}</span>
			<span>Errors {live?.encoderErrors ?? '—'}</span>
		</div>
		{@render children()}
	</Card.Content>
</Card.Root>

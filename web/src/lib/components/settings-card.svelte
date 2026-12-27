<script lang="ts">
	import { INVERT_SETTINGS, SETTINGS } from '$lib/settings';
	import type { Stick } from '$lib/stick.svelte';
	import AutoTuneDialog from './auto-tune-dialog.svelte';
	import { Button } from './ui/button';
	import * as Card from './ui/card';
	import { Input } from './ui/input';
	import { Label } from './ui/label';
	import { Switch } from './ui/switch';

	let { stick }: { stick: Stick } = $props();

	const changeFrom = (id: number, input: HTMLInputElement) => {
		if (input.value !== '' && input.reportValidity()) {
			stick.changeSetting(id, input.valueAsNumber);
		}
	};
</script>

<Card.Root size="sm">
	<Card.Header>
		<Card.Title>Settings</Card.Title>
		<Card.Action class="flex gap-2">
			<AutoTuneDialog {stick} />
			<Button
				size="sm"
				variant="outline"
				disabled={!stick.isConnected || stick.isEnergised}
				onclick={stick.save}
			>
				Save
			</Button>
		</Card.Action>
	</Card.Header>
	<Card.Content class="grid grid-cols-2 gap-3 sm:grid-cols-4">
		{#each SETTINGS as { id, label, unit } (id)}
			{const setting = $derived(stick.settings.get(id))}
			<div class="space-y-1.5">
				<Label for="setting-{id}">
					{label}
					<span class="font-normal text-muted-foreground">{unit}</span>
				</Label>
				<Input
					id="setting-{id}"
					type="number"
					min={setting?.minimum}
					max={setting?.maximum}
					disabled={!setting}
					value={setting?.value}
					onchange={(event) => changeFrom(id, event.currentTarget)}
				/>
			</div>
		{/each}
		{#each INVERT_SETTINGS as { id, label } (id)}
			{const setting = $derived(stick.settings.get(id))}
			<div class="flex items-center gap-2">
				<Switch
					id="setting-{id}"
					disabled={!setting || stick.isEnergised}
					bind:checked={
						() => setting?.value === 1, (checked) => stick.changeSetting(id, Number(checked))
					}
				/>
				<Label for="setting-{id}">{label}</Label>
			</div>
		{/each}
	</Card.Content>
</Card.Root>

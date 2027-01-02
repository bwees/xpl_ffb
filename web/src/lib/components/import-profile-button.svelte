<script lang="ts">
	import type { Flight } from '$lib/flight.svelte';
	import { Button } from './ui/button';

	let { flight }: { flight: Flight } = $props();

	let files = $state<FileList>();
	let input: HTMLInputElement;

	const importFile = async () => {
		const file = files?.item(0);
		if (file) {
			await flight.importProfile(file);
			input.value = '';
		}
	};
</script>

<input
	bind:this={input}
	bind:files
	type="file"
	accept=".json,application/json"
	aria-label="Profile file"
	class="hidden"
	onchange={importFile}
/>
<Button size="sm" variant="outline" disabled={!flight.tuning} onclick={() => input.click()}>
	Import profile
</Button>

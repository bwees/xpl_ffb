<script lang="ts">
	import { BOARDS, BUTTONS, type Channel, CHANNEL_COUNT, HATS } from '$lib/buttons';
	import type { Stick } from '$lib/stick.svelte';
	import { cn } from '$lib/utils';
	import ArrowDown from '@lucide/svelte/icons/arrow-down';
	import ArrowLeft from '@lucide/svelte/icons/arrow-left';
	import ArrowRight from '@lucide/svelte/icons/arrow-right';
	import ArrowUp from '@lucide/svelte/icons/arrow-up';
	import type { Snippet } from 'svelte';
	import * as Card from './ui/card';

	let { stick }: { stick: Stick } = $props();

	const DIRECTIONS = [
		{ key: 'up', icon: ArrowUp, cell: 'col-start-2 row-start-1' },
		{ key: 'left', icon: ArrowLeft, cell: 'col-start-1 row-start-2' },
		{ key: 'right', icon: ArrowRight, cell: 'col-start-3 row-start-2' },
		{ key: 'down', icon: ArrowDown, cell: 'col-start-2 row-start-3' }
	] as const;

	const CHANNELS = Array.from({ length: CHANNEL_COUNT }, (_, channel) => channel);
</script>

{#snippet lamp(source: Channel, className: string, label: string, content: Snippet)}
	<div
		role="img"
		aria-label="{label}{stick.isPressed(source) ? ' pressed' : ''}"
		class={cn(
			'flex items-center justify-center rounded-md bg-muted text-xs text-muted-foreground tabular-nums',
			stick.isPressed(source) && 'bg-primary text-primary-foreground',
			className
		)}
	>
		{@render content()}
	</div>
{/snippet}

<Card.Root size="sm">
	<Card.Header>
		<Card.Title>Buttons</Card.Title>
	</Card.Header>
	<Card.Content class="space-y-4">
		<div class="grid grid-cols-2 gap-4 sm:grid-cols-4 lg:grid-cols-2">
			{#each HATS as hat (hat.name)}
				<div class="flex flex-col items-center gap-1.5">
					<div class="grid grid-cols-3 gap-1">
						{#each DIRECTIONS as { key, icon: Icon, cell } (key)}
							{#snippet arrow()}<Icon class="size-4" />{/snippet}
							{@render lamp(hat[key], cn('size-8', cell), `${hat.name} ${key}`, arrow)}
						{/each}
					</div>
					<span class="text-muted-foreground">{hat.name}</span>
				</div>
			{/each}
		</div>
		<div class="grid grid-cols-6 gap-1">
			{#each BUTTONS as { name, source } (name)}
				{#snippet text()}{name}{/snippet}
				{@render lamp(source, 'h-8', name, text)}
			{/each}
		</div>
		{#each BOARDS as board (board)}
			<div class="space-y-1">
				<span class="text-muted-foreground capitalize">{board} PCB</span>
				<div class="grid grid-cols-8 gap-1">
					{#each CHANNELS as channel (channel)}
						{#snippet number()}{channel}{/snippet}
						{@render lamp({ board, channel }, 'h-6', `${board} ${channel}`, number)}
					{/each}
				</div>
			</div>
		{/each}
	</Card.Content>
</Card.Root>

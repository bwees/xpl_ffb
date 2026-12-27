import { toast } from 'svelte-sonner';

export async function reportErrors(action: () => Promise<void>) {
	try {
		await action();
	} catch (error) {
		toast.error(error instanceof Error ? error.message : String(error));
	}
}

import { reportErrors } from './report-errors';

const VENDOR_ID = 0x1209;
const PRODUCT_ID = 0x0001;
const USAGE_PAGE = 0xff00;
const NO_REPORT_ID = 0;

const SOCKET_PATH = '/api/stick';
const RECONNECT_MS = 1000;

export type Frame = Uint8Array<ArrayBuffer>;

export type LinkEvents = {
	onOpen: () => Promise<void>;
	onClose: () => void;
	onFrame: (frame: DataView) => void;
};

export interface StickLink {
	readonly isSupported: boolean;
	readonly connect?: () => Promise<void>;
	listen(events: LinkEvents): () => void;
	send(frame: Frame): Promise<void>;
}

const isControlInterface = (device: HIDDevice) =>
	device.vendorId === VENDOR_ID &&
	device.productId === PRODUCT_ID &&
	device.collections.some((collection) => collection.usagePage === USAGE_PAGE);

export class WebHidLink implements StickLink {
	readonly isSupported = 'hid' in navigator;

	#device?: HIDDevice;
	#events?: LinkEvents;

	listen(events: LinkEvents) {
		this.#events = events;
		if (!this.isSupported) {
			return () => {};
		}
		const onConnect = ({ device }: HIDConnectionEvent) => reportErrors(() => this.#open([device]));
		const onDisconnect = ({ device }: HIDConnectionEvent) => {
			if (device === this.#device) {
				this.#close();
			}
		};
		navigator.hid.addEventListener('connect', onConnect);
		navigator.hid.addEventListener('disconnect', onDisconnect);
		reportErrors(async () => this.#open(await navigator.hid.getDevices()));
		return () => {
			navigator.hid.removeEventListener('connect', onConnect);
			navigator.hid.removeEventListener('disconnect', onDisconnect);
			this.#close();
		};
	}

	connect = async () => {
		const filters = [{ vendorId: VENDOR_ID, productId: PRODUCT_ID, usagePage: USAGE_PAGE }];
		await this.#open(await navigator.hid.requestDevice({ filters }));
	};

	async send(frame: Frame) {
		await this.#device?.sendReport(NO_REPORT_ID, frame);
	}

	async #open(devices: HIDDevice[]) {
		const device = devices.find(isControlInterface);
		if (!device || this.#device) {
			return;
		}
		this.#device = device;
		try {
			await device.open();
			device.addEventListener('inputreport', this.#onReport);
			await this.#events?.onOpen();
		} catch (error) {
			this.#close();
			throw error;
		}
	}

	#close() {
		this.#device?.removeEventListener('inputreport', this.#onReport);
		this.#device?.close();
		this.#device = undefined;
		this.#events?.onClose();
	}

	#onReport = ({ data }: HIDInputReportEvent) => this.#events?.onFrame(data);
}

export class SocketLink implements StickLink {
	readonly isSupported = true;

	#socket?: WebSocket;

	listen(events: LinkEvents) {
		const url = new URL(SOCKET_PATH, location.href);
		url.protocol = url.protocol.replace('http', 'ws');
		let retry: ReturnType<typeof setTimeout>;
		let isStopped = false;
		const open = () => {
			const socket = new WebSocket(url);
			socket.binaryType = 'arraybuffer';
			socket.onopen = () => reportErrors(events.onOpen);
			socket.onmessage = ({ data }: MessageEvent<ArrayBuffer>) =>
				events.onFrame(new DataView(data));
			socket.onclose = () => {
				events.onClose();
				if (!isStopped) {
					retry = setTimeout(open, RECONNECT_MS);
				}
			};
			this.#socket = socket;
		};
		open();
		return () => {
			isStopped = true;
			clearTimeout(retry);
			this.#socket?.close();
		};
	}

	async send(frame: Frame) {
		if (this.#socket?.readyState === WebSocket.OPEN) {
			this.#socket.send(frame);
		}
	}
}

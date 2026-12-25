const paths = {
  close: 'M6 6l12 12M18 6 6 18',
  edit: 'M4 16l12-12a2 2 0 0 1 3 0l1 1a2 2 0 0 1 0 3L8 20l-5 1Z M14 6l4 4',
  pin: 'M20 10c0 5-8 12-8 12S4 15 4 10a8 8 0 1 1 16 0M15 10a3 3 0 1 1-6 0 3 3 0 1 1 6 0',
  package: 'M3 7l9-5 9 5v10l-9 5-9-5V7Zm0 0 9 5 9-5m-9 5v10M7.5 4.5l9 5',
  flag: 'M5 21V4c4-4 10 4 15 0v10c-5 4-11-4-15 0',
  drone: 'M5 5l14 14M19 5 5 19M8 5a3 3 0 1 1-6 0 3 3 0 0 1 6 0M22 5a3 3 0 1 1-6 0 3 3 0 0 1 6 0M8 19a3 3 0 1 1-6 0 3 3 0 0 1 6 0M22 19a3 3 0 1 1-6 0 3 3 0 0 1 6 0M15 12a3 3 0 1 1-6 0 3 3 0 0 1 6 0',
  target: 'M20 12a8 8 0 1 1-16 0 8 8 0 0 1 16 0M12 2v5m0 10v5M2 12h5m10 0h5M11 12h2',
  swap: 'M7 20V4L3 8m14-4v16l4-4',
  refresh: 'M20 10a8 8 0 1 0-1 7M20 4v6h-6',
  fit: 'M3 9V3h6m6 0h6v6m0 6v6h-6m-6 0H3v-6',
  route: 'M7 18a2.5 2.5 0 1 1-5 0 2.5 2.5 0 0 1 5 0M22 6a2.5 2.5 0 1 1-5 0 2.5 2.5 0 0 1 5 0M7 18h9a3 3 0 0 0 0-6H8a3 3 0 0 1 0-6h9',
  launch: 'M3 10 21 3l-7 18-3-8-8-3Zm8 3L21 3',
  plus: 'M5 12h14M12 5v14', minus: 'M5 12h14',
  download: 'M12 3v12m-5-5 5 5 5-5M4 15v5h16v-5',
  play: 'M6 4l13 8-13 8Z', pause: 'M8 5v14M16 5v14',
  stop: 'M5 5h14v14H5Z', check:'M4 12l5 5L20 6',
  layers: 'M2 7l10-5 10 5-10 5L2 7Zm0 5 10 5 10-5M2 17l10 5 10-5',
  altitude: 'M4 20h16M12 16V3M7 8l5-5 5 5',
  pulse: 'M2 12h5l3-8 4 16 3-8h5',
}
export default function Icon({ name, size = 17 }: { name: keyof typeof paths, size?: number }) {
  return <svg width={size} height={size} viewBox="0 0 24 24" fill="none" aria-hidden="true"
    stroke="currentColor" strokeWidth="1.8" strokeLinecap="round" strokeLinejoin="round">
    <path d={paths[name]} />
  </svg>
}

import ja from './ja.json';

export type MessageKey = keyof typeof ja;

const messages: Record<string, string> = ja;

/** 文言の取得 (FR-13)。{name} を params の値で置き換える。未定義のキーはキーそのものを返す。 */
export function t(key: MessageKey, params?: Record<string, string | number>): string {
  let s = messages[key] ?? key;
  if (params) for (const [k, v] of Object.entries(params)) s = s.replaceAll(`{${k}}`, String(v));
  return s;
}

/** キーがあれば文言、なければ fallback (スキーマ由来の値など、文言が用意されていないことがあるもの)。 */
export function tOr(key: string, fallback: string): string {
  return messages[key] ?? fallback;
}

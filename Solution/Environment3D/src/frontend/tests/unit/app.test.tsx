import { render, screen } from '@testing-library/react';
import { expect, test } from 'vitest';
import { App } from '../../src/App';

test('タイトルを表示する', () => {
  render(<App />);
  expect(screen.getByText('Environment3D')).toBeTruthy();
});

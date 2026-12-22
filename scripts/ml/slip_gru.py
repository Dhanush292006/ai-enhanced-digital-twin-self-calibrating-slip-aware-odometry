"""Stacked 64/32-unit GRU for wheel slip and motion residual regression."""
import torch
from torch import nn


class SlipGRU(nn.Module):
    def __init__(self, input_size, hidden1=64, hidden2=32, output_size=4):
        super().__init__()
        self.gru1 = nn.GRU(input_size, hidden1, batch_first=True)
        self.gru2 = nn.GRU(hidden1, hidden2, batch_first=True)
        self.head = nn.Linear(hidden2, output_size)

    def forward(self, x):
        h, _ = self.gru1(x)
        h, _ = self.gru2(h)
        out = self.head(h[:, -1, :])
        return torch.cat((torch.tanh(out[:, :2]), out[:, 2:]), dim=1)

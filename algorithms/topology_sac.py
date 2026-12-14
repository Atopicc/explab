"""Discrete soft actor-critic for the pinned MARMot Lab exploration workers."""

import math
from copy import deepcopy

import torch
from torch import nn


def unpack(batch):
    """Keep privileged graph and team indices out of the policy inputs."""
    if len(batch) == 40:
        obs = (*batch[:8], batch[38])
        future = (*batch[11:19], batch[39])
        state = (*batch[19:27], batch[38], batch[35], batch[36])
        following = (*batch[27:35], batch[39], batch[36], batch[37])
        return obs, future, state, following, *batch[8:11]
    obs, future = batch[:6], batch[9:15]
    if len(batch) == 27:
        return obs, future, batch[15:21], batch[21:27], *batch[6:9]
    if len(batch) == 15:
        return obs, future, obs, future, *batch[6:9]
    raise ValueError("Unexpected exploration replay schema")


def policy(model, p):
    dims = [p.NODE_INPUT_DIM, p.EMBEDDING_DIM]
    if hasattr(p, "NUM_ANGLES_BIN"):
        dims.append(p.NUM_ANGLES_BIN)
    return model.PolicyNet(*dims)


class Learner(nn.Module):
    def __init__(self, method, model, p, device):
        super().__init__()
        self.ir2 = method == "ir2"
        self.actor = policy(model, p)
        dims = [p.NODE_INPUT_DIM + int(method == "large"), p.EMBEDDING_DIM]
        if method == "marvel":
            dims.extend([p.NUM_ANGLES_BIN, p.TRAIN_ALGO])
        self.critics = nn.ModuleList(model.QNet(*dims) for _ in range(2))
        self.targets = deepcopy(self.critics).eval().requires_grad_(False)
        self.log_alpha = nn.Parameter(
            torch.tensor([float(getattr(p, "INITIAL_LOG_ALPHA", -2))])
        )
        self.to(device)
        self.optimizers = [
            torch.optim.Adam(net.parameters(), lr=p.LR)
            for net in (self.actor, *self.critics)
        ]
        self.optimizers.append(torch.optim.Adam([self.log_alpha], lr=1e-4))
        self.target_entropy = 0.05 * math.log(p.K_SIZE)
        self.gamma = p.GAMMA

    @staticmethod
    def optimize(opt, loss, limit):
        opt.zero_grad()
        loss.backward()
        nn.utils.clip_grad_norm_(
            opt.param_groups[0]["params"], limit, error_if_nonfinite=True
        )
        opt.step()

    def values(self, net, state):
        output = net(*state)
        return output[0] if self.ir2 else output

    def update(self, batch):
        obs, future, state, following, action, reward, done = unpack(batch)
        alpha = self.log_alpha.detach().exp()
        with torch.no_grad():
            q = torch.minimum(*(self.values(net, state) for net in self.critics))
        logp = self.actor(*obs)
        loss = (logp.exp().unsqueeze(2) * (alpha * logp.unsqueeze(2) - q)).sum(1).mean()
        if not self.ir2:
            self.optimize(self.optimizers[0], loss, 100)
        with torch.no_grad():
            next_logp = self.actor(*future).unsqueeze(2)
            next_q = torch.minimum(
                *(self.values(net, following) for net in self.targets)
            )
            value = (next_logp.exp() * (next_q - alpha * next_logp)).sum(
                1, keepdim=True
            )
            target = reward + self.gamma * (1 - done) * value
        if self.ir2:
            self.optimize(self.optimizers[0], loss, 5)
        losses = {"actor_loss": loss.item()}
        for i, critic in enumerate(self.critics, 1):
            predicted = self.values(critic, state).gather(1, action)
            loss = nn.functional.mse_loss(predicted, target)
            self.optimize(self.optimizers[i], loss, 2000 if self.ir2 else 20000)
            losses[f"q{i}_loss"] = loss.item()
        entropy = (logp.detach() * logp.detach().exp()).sum(-1)
        loss = -(self.log_alpha * (entropy + self.target_entropy)).mean()
        self.optimize(self.optimizers[-1], loss, math.inf)
        return dict(losses, alpha_loss=loss.item(), alpha=self.log_alpha.exp().item())

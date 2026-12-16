import matplotlib.pyplot as plt

plt.rcParams.update({'axes.spines.top': False, 'axes.spines.right': False,
                     'axes.spines.left': False, 'axes.edgecolor': '#a0afbc',
                     'axes.grid': True, 'grid.alpha': .19, 'font.size': 10,
                     'axes.prop_cycle': plt.cycler(color=['#007c83','#d45231','#39498c','#92702e'])})


def panels(title, labels, xlabel='Time (s)'):
    fig, axes = plt.subplots(len(labels), 1, figsize=(9, 2.3*len(labels)+.65),
                             sharex=True, layout='constrained')
    fig.suptitle(title, weight='bold', color='#192d46', fontsize=15)
    for ax, label in zip(axes, labels):
        ax.set_ylabel(label)
    axes[-1].set_xlabel(xlabel)
    return axes

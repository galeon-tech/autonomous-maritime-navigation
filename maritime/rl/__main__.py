"""Single-run V6 training/evaluation and shared movie export. See maritime.v7.experiment for paired V7 runs."""
import argparse
import sys


def main():
    parser=argparse.ArgumentParser(description='Train, evaluate or render maritime navigation policies')
    parser.add_argument('command',choices=('train','evaluate','movie'))
    args=parser.parse_args(sys.argv[1:2]);rest=sys.argv[2:]
    sys.argv=[f'{sys.argv[0]} {args.command}',*rest]
    if args.command=='train':
        from ..v6.train import main as command
    elif args.command=='evaluate':
        from ..v6.evaluate import main as command
    else:
        from .movie import main as command
    command()


if __name__=='__main__':main()

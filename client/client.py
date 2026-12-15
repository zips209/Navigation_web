"""Standalone CLI using the same navigation transport as the web server."""
from bxi_client import ApiError, NavigationClient as WebClient, decode_cloud, decode_grid
from bxi_client import main as run_cli


class NavigationClient(WebClient):
    client_id = "bxi-navigation-client"


def main():
    run_cli(NavigationClient)


if __name__ == "__main__":
    main()
